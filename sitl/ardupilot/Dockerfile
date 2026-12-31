# ArduPilot's own ready-made simulator of a multicopter, one static file. GPL-3.0; it is run as it is and talked to by MAVLink only.
FROM --platform=linux/amd64 scratch
ADD --chmod=755 --checksum=sha256:37e8502e9dd7ed19f4e825c37e2992f4128d41f1cc92837c1dc07a172b62cb1e \
    https://firmware.ardupilot.org/Copter/stable-4.7.3/SITL_x86_64_linux_gnu/arducopter /arducopter
COPY copter.parm /copter.parm
WORKDIR /run
ENTRYPOINT ["/arducopter", "--model", "quad", "--defaults", "/copter.parm", "--serial0", "tcp:0", "--serial1", "tcp:2"]
