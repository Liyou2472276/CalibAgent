FROM ros:humble-ros-base-jammy@sha256:afb40d6be65331c20a114d4e229a7ef099fed1b17bf6370daee193514b32aa16
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV ROS_DISTRO=humble
WORKDIR /workspace/calibagent

COPY env/robot/rosdep.lock-or-install-manifest.txt /tmp/p8-rosdep-install.txt
RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates git python3-pip \
    && grep -Ev '^[[:space:]]*(#|$)' /tmp/p8-rosdep-install.txt \
       | xargs -r apt-get install -y --no-install-recommends \
    && rm -rf /var/lib/apt/lists/* /tmp/p8-rosdep-install.txt

COPY env/robot/requirements.lock.txt /tmp/p8-requirements.lock.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/p8-requirements.lock.txt \
    && rm /tmp/p8-requirements.lock.txt

COPY . .
RUN python3 -m pip install --no-cache-dir --no-deps .

