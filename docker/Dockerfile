FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    RUNS_IN_DOCKER=true \
    GIT_TERMINAL_PROMPT=0

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates curl git sudo wget gnupg lsb-release \
    software-properties-common python3 python3-pip \
    && rm -rf /var/lib/apt/lists/*

ARG PX4_REF=v1.16.0
RUN git clone --depth 1 --branch "${PX4_REF}" --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot
WORKDIR /opt/PX4-Autopilot
RUN bash Tools/setup/ubuntu.sh --no-nuttx
RUN apt-get update && apt-get install -y --no-install-recommends libqt5svg5 && rm -rf /var/lib/apt/lists/*
RUN git -C platforms/nuttx/NuttX/nuttx fetch --tags
RUN make px4_sitl_default

COPY docker/start.sh /usr/local/bin/start-swarm.sh
RUN chmod +x /usr/local/bin/start-swarm.sh
WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/start-swarm.sh"]
