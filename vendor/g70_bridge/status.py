"""Translate G70 telemetry into the standard GnssStatus message."""

import math


def populate_status(message, telemetry, stamp, antenna_frame, *, now, last_fix, velocity_at):
    message.header.stamp = stamp
    message.header.frame_id = antenna_frame
    message.state = getattr(
        message, "STATE_" + telemetry["state"], message.STATE_UNKNOWN_QUALITY
    )
    quality = telemetry.get("receiver_quality")
    message.receiver_quality = (
        quality if isinstance(quality, int) and 0 <= quality <= 127
        else message.QUALITY_UNKNOWN
    )
    satellites = telemetry.get("satellites")
    message.satellites = (
        satellites if isinstance(satellites, int) and 0 <= satellites < message.SATELLITES_UNKNOWN
        else message.SATELLITES_UNKNOWN
    )
    for key in ("measurement_age_s", "hdop", "differential_age_s"):
        value = telemetry.get(key)
        setattr(message, key, float(value) if value is not None else math.nan)
    message.utc_time = telemetry.get("utc_time") or ""
    message.fix_stamp_valid = last_fix is not None
    message.fix_age_s = math.nan
    message.position_covariance_source = message.COVARIANCE_SOURCE_UNKNOWN
    if last_fix is not None:
        message.fix_stamp, received_at, receiver_covariance = last_fix
        message.fix_age_s = now - received_at
        if receiver_covariance:
            message.position_covariance_source = message.COVARIANCE_SOURCE_RECEIVER
    message.link_state = message.LINK_UP if telemetry["serial_state"] == "OPEN" else message.LINK_DOWN
    message.link_error = telemetry.get("serial_error") or ""
    correction = telemetry["ntrip"]
    if correction["state"] in ("CONNECTED", "STREAMING"):
        message.correction_state = message.CORRECTION_UP
    elif correction["state"] == "PASSWORD_NOT_CONFIGURED":
        message.correction_state = message.CORRECTION_DISABLED
    else:
        message.correction_state = message.CORRECTION_DOWN
    age = correction.get("rtcm_age_s")
    message.correction_age_s = float(age) if age is not None else math.nan
    message.corrections_fresh = correction["corrections_fresh"]
    message.velocity_age_s = now - velocity_at if velocity_at is not None else math.nan
    return message
