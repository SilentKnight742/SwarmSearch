# Mission node: planner, belief map and simulated camera. Speaks only MQTT.
FROM ubuntu:24.04
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3 python3-venv \
 && rm -rf /var/lib/apt/lists/*
# The optional "build_ca" secret is only for building behind a
# TLS-inspecting proxy; normal builds don't need it.
RUN --mount=type=secret,id=build_ca,required=false \
    if [ -f /run/secrets/build_ca ]; then export PIP_CERT=/run/secrets/build_ca; fi \
 && python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir numpy==2.3.5 paho-mqtt==2.1.0
ENV PATH=/opt/venv/bin:$PATH PYTHONPATH=/app PYTHONUNBUFFERED=1
COPY src/swarmsearch /app/swarmsearch
ENTRYPOINT ["python", "-m", "swarmsearch.mission_node"]
