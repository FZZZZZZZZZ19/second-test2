#ifndef VEHICLE_CALIBRATION_H
#define VEHICLE_CALIBRATION_H
/* Measured 2026-11-17: wheel diameter 33.7 mm, track 166.6 mm.
 * SI units below. Saved Flash parameters override these boot defaults; update the hardware menu too. */
#define CAL_WHEEL_LEFT_M 0.0337f
#define CAL_WHEEL_RIGHT_M 0.0337f
#define CAL_TRACK_M 0.1666f
/* MT6701CT-ACD: 1024 PPR, existing TIM TI2 x2 counting, wheel shaft 1:1.
 * Do not use 16384 (absolute angle resolution) or 4096 (TI12 x4).
 * Latest bench report: forward raw counts left negative, right positive. */
#define CAL_ENCODER_SIGN_LEFT (-1)
#define CAL_ENCODER_SIGN_RIGHT 1
#define CAL_COUNTS_LEFT 2048.0f
#define CAL_COUNTS_RIGHT 2048.0f

/* Ground calibration uses native image coordinates: image[v][u],
 * 120 rows by 188 columns, origin at the top left of the full frame.
 * x is right, z is forward, both in metres, measured from the vehicle reference point. */
#define CAL_GROUND_H0 0.0045366634f
#define CAL_GROUND_H1 -0.000223055189f
#define CAL_GROUND_H2 -0.439942106f
#define CAL_GROUND_H3 -0.000210106974f
#define CAL_GROUND_H4 -0.0030013693f
#define CAL_GROUND_H5 0.561728764f
#define CAL_GROUND_H6 0.000546354536f
#define CAL_GROUND_H7 0.0137539169f
#endif
