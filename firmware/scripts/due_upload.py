"""Select flash boot before resetting a Due programmed through ST-Link.

PlatformIO normally ends with `program ... verify reset`. After ERASE or
ROM recovery that leaves GPNVM1 clear and reboots into SAM-BA, not our image.
Keep PlatformIO's probe/target setup, but set GPNVM1 between verify and reset.
"""


def flash_boot_flags(flags):
    old = " verify reset; shutdown;"
    new = " verify; at91sam3 gpnvm set 1; reset run; shutdown;"
    matches = sum(str(flag).count(old) for flag in flags)
    if matches != 1:
        raise RuntimeError("Due upload: PlatformIO OpenOCD command changed; check boot selection")
    return [str(flag).replace(old, new) for flag in flags]


Import("env")  # noqa: F821 -- supplied by PlatformIO/SCons
if env.subst("$UPLOAD_PROTOCOL") == "stlink":  # noqa: F821
    env.Replace(UPLOADERFLAGS=flash_boot_flags(env["UPLOADERFLAGS"]))  # noqa: F821
