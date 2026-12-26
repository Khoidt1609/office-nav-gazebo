"""Simulation delivery workflow, independent of ROS so it can be tested offline."""
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple
import math

from final_layout import GOALS, SPAWN


@dataclass(frozen=True)
class Station:
    key: str
    name: str
    pose: Tuple[float, float, float]


def _station(key, name, layout_key):
    return Station(key, name, GOALS[layout_key])


PICKUPS = {
    'printing': _station('printing', 'Phòng in', 'printing_pickup'),
    'archive': _station('archive', 'Phòng lưu trữ', 'archive_pickup'),
}
DROPOFFS = {
    'admin': _station('admin', 'Phòng hành chính', 'admin_delivery'),
    'meeting': _station('meeting', 'Phòng họp', 'meeting_delivery'),
    'staff': _station('staff', 'Phòng nhân viên', 'staff_delivery'),
}
RETURNS = {
    'home': Station('home', 'Vị trí xuất phát', SPAWN),
    'reception': _station('reception', 'Lễ tân', 'reception_return'),
}


@dataclass(frozen=True)
class Mission:
    pickup: Station
    dropoff: Station
    return_station: Optional[Station]
    handling_seconds: float = 2.0

    @classmethod
    def create(cls, pickup='printing', dropoff='admin', return_to='home',
               handling_seconds=2.0):
        if not math.isfinite(handling_seconds) or handling_seconds < 0:
            raise ValueError('handling_seconds must be finite and nonnegative')
        if pickup not in PICKUPS or dropoff not in DROPOFFS:
            raise ValueError('Unknown pickup or dropoff station')
        if return_to != 'none' and return_to not in RETURNS:
            raise ValueError('Unknown return station')
        return cls(PICKUPS[pickup], DROPOFFS[dropoff],
                   RETURNS.get(return_to), handling_seconds)


class Result(str, Enum):
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'
    CANCELED = 'CANCELED'


@dataclass(frozen=True)
class Outcome:
    result: Result
    detail: str = ''


@dataclass(frozen=True)
class Status:
    state: str
    carrying: bool
    target: Optional[Station]
    detail: str = ''


def run_mission(mission, backend):
    """Sequence one mission. Failure/cancel never causes a later leg to start.

    Backend contracts:
      publish(Status), wait_ready() -> Outcome,
      navigate(Station) -> Outcome, hold(sim_seconds) -> Outcome,
      cancel_active() -> (terminal_confirmed: bool, detail: str).
    Loading/unloading are simulated dwell times, not physical manipulation.
    """
    carrying = False
    target = None

    def emit(state, detail=''):
        status = Status(state, carrying, target, detail)
        backend.publish(status)
        return status

    def stop(outcome):
        # Confirm termination if a goal may still be active. Never send another.
        try:
            confirmed, detail = backend.cancel_active()
        except Exception as exc:
            confirmed, detail = False, 'Could not confirm goal termination: ' + str(exc)
        state = 'CANCELED' if outcome.result == Result.CANCELED and confirmed else 'FAILED'
        note = '; '.join(part for part in (outcome.detail, detail) if part)
        if not confirmed:
            note += '; WARNING: goal termination unconfirmed; inspect Nav2 before issuing another goal.'
        return emit(state, note)

    try:
        emit('WAITING_NAV2', 'Waiting for active Nav2')
        result = backend.wait_ready()
        if result.result != Result.SUCCEEDED:
            return stop(result)

        target = mission.pickup
        emit('GOING_TO_PICKUP')
        result = backend.navigate(target)
        if result.result != Result.SUCCEEDED:
            return stop(result)

        emit('LOADING', 'Simulated pickup')
        result = backend.hold(mission.handling_seconds)
        if result.result != Result.SUCCEEDED:
            return stop(result)
        carrying = True
        emit('LOADED')

        target = mission.dropoff
        emit('GOING_TO_DROPOFF')
        result = backend.navigate(target)
        if result.result != Result.SUCCEEDED:
            return stop(result)

        emit('UNLOADING', 'Simulated handover')
        result = backend.hold(mission.handling_seconds)
        if result.result != Result.SUCCEEDED:
            return stop(result)
        carrying = False
        emit('DELIVERED')

        if mission.return_station is not None:
            target = mission.return_station
            emit('RETURNING')
            result = backend.navigate(target)
            if result.result != Result.SUCCEEDED:
                return stop(result)

        return emit('COMPLETED', 'Delivery mission completed')
    except KeyboardInterrupt:
        return stop(Outcome(Result.CANCELED, 'Interrupted by operator'))
    except Exception as exc:
        return stop(Outcome(Result.FAILED, f'{type(exc).__name__}: {exc}'))
