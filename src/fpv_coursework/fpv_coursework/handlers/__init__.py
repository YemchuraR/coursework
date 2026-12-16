"""Обробник для кожного стану польоту (FINISHED і ERROR - кінцеві, без обробника)."""
from ..flight_state import FlightState
from .flying import FlyingHandler
from .hovering import HoveringHandler
from .landing import LandingHandler, WaitingForLandingHandler
from .preflight import (ArmingHandler, PrearmCheckHandler, SettingGuidedHandler,
                        TakingOffHandler, WaitingForSystemHandler)

HANDLERS = {
    FlightState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    FlightState.PREARM_CHECK: PrearmCheckHandler(),
    FlightState.SETTING_GUIDED: SettingGuidedHandler(),
    FlightState.ARMING: ArmingHandler(),
    FlightState.TAKING_OFF: TakingOffHandler(),
    FlightState.HOVERING: HoveringHandler(),
    FlightState.FLYING: FlyingHandler(),
    FlightState.LANDING: LandingHandler(),
    FlightState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
}
