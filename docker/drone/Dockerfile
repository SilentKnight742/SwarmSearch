# syntax=docker/dockerfile:1.7
#
# One "airframe" container = ArduCopter SITL (the flight controller)
# + the SwarmSearch companion process (the onboard computer that bridges
# MAVLink to MQTT). Each drone in docker-compose.yml is one of these.
#
# Build stages:
#   ardupilot-clone  fetch ArduPilot source from GitHub
#   ardupilot-src    just the source tree (can be overridden with a local
#                    checkout: --build-context ardupilot-src=/path/to/ardupilot)
#   sitl-build       compile the ArduCopter SITL binary
#   drone            small runtime image

ARG ARDUPILOT_REF=Copter-4.6.3

FROM ubuntu:24.04 AS ardupilot-clone
ARG ARDUPILOT_REF
RUN apt-get update \
 && apt-get install -y --no-install-recommends git ca-certificates \
 && rm -rf /var/lib/apt/lists/*
RUN git clone --depth 1 --branch "${ARDUPILOT_REF}" https://github.com/ArduPilot/ardupilot /src \
 && cd /src \
 && git submodule update --init --recursive --depth 1 \
        modules/waf modules/mavlink \
        modules/DroneCAN/DSDL modules/DroneCAN/dronecan_dsdlc \
        modules/DroneCAN/libcanard modules/DroneCAN/pydronecan

FROM scratch AS ardupilot-src
COPY --from=ardupilot-clone /src /

FROM ubuntu:24.04 AS sitl-build
RUN apt-get update \
 && apt-get install -y --no-install-recommends g++ make git pkg-config python3 python3-venv \
 && rm -rf /var/lib/apt/lists/*
# Python packages the ArduPilot build scripts (waf, MAVLink generator) need.
# The optional "build_ca" secret is only for building behind a
# TLS-inspecting proxy; normal builds don't need it.
RUN --mount=type=secret,id=build_ca,required=false \
    if [ -f /run/secrets/build_ca ]; then export PIP_CERT=/run/secrets/build_ca; fi \
 && python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir empy==3.3.4 pexpect future lxml setuptools dronecan
ENV PATH=/opt/venv/bin:$PATH
COPY --from=ardupilot-src / /ardupilot
WORKDIR /ardupilot
RUN ./waf configure --board sitl --no-submodule-update \
 && ./waf copter \
 && strip build/sitl/bin/arducopter

FROM ubuntu:24.04 AS drone
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3 python3-venv libstdc++6 \
 && rm -rf /var/lib/apt/lists/*
RUN --mount=type=secret,id=build_ca,required=false \
    if [ -f /run/secrets/build_ca ]; then export PIP_CERT=/run/secrets/build_ca; fi \
 && python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir pymavlink==2.4.50 paho-mqtt==2.1.0
ENV PATH=/opt/venv/bin:$PATH
COPY --from=sitl-build /ardupilot/build/sitl/bin/arducopter /opt/ardupilot/arducopter
COPY --from=sitl-build /ardupilot/Tools/autotest/default_params/copter.parm /opt/ardupilot/copter.parm
COPY docker/drone/sitl.parm /opt/ardupilot/sitl.parm
COPY src/swarmsearch /app/swarmsearch
WORKDIR /work
ENV PYTHONPATH=/app PYTHONUNBUFFERED=1
ENTRYPOINT ["python", "-m", "swarmsearch.companion"]
