from dragonpilot.settings import tr

ITEMS = [
  {
    "section": "Longitudinal",
    "key": "dp_lon_turn_decel",
    "type": "toggle_item",
    "title": lambda: tr("Blinker Decel / Big-Angle No-Accel"),
    "description": lambda: tr("2 seconds after the blinker turns on, decelerates toward 15 km/h (ramping from 0.5 to 1.2 m/s^2); pauses the decel when the steering wheel passes 15 degrees but still blocks positive accel; blocks positive accel when the steering wheel passes 60 degrees and speed is above 15 km/h (independent of the blinker, for U-turns, parking and spiral ramps). Fully yields while the gas is pressed."),
    "default": "1",
    "flags": "PERSISTENT",
    "param_type": "BOOL",
  },
  {
    "section": "Longitudinal",
    "key": "dp_lon_gas_long_cancel",
    "type": "toggle_item",
    "title": lambda: tr("Gas-Pedal Longitudinal Hold"),
    "description": lambda: tr("Pressing the gas suspends the whole longitudinal layer (the car coasts, neither accelerating nor braking on its own), and it resumes 0.2 s after the pedal is released, with the acceleration ramping in smoothly to avoid abrupt braking when a lead is close. If longitudinal was cancelled by brake or key, pressing/releasing the gas will NOT bring it back — you must re-engage. Suspending does not cancel the car's own ACC."),
    "default": "1",
    "flags": "PERSISTENT",
    "param_type": "BOOL",
  },
]
