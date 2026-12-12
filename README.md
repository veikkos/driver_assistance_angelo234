# Fork of angelo234/driver_assistance_angelo234

Changes for https://github.com/veikkos/e90-can-cluster/ and https://github.com/veikkos/f02-can-cluster/:

- ACC values and the collision warning are exported to the vehicle electrics.
- Smoother ACC following, throttle capped at 60 % (45 % while following). By xilax24.
- High Beam Assistant replaces the broken Auto Headlight Dimming. On by default, numpad `.` toggles
  it. Exports `highBeamAssist`. By xilax24.
- Lane Camera sees the painted lane lines next to the car from 70 km/h. On by default, "Toggle Lane
  Camera" (no default key) toggles it. Exports `laneCamera`, `laneLineLeft` and `laneLineRight`.
  By xilax24.

Otherwise angelo234's work with his licence!
