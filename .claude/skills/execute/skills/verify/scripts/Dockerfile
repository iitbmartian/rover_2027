# Tools image for local checks. BASE is the container image of the CI test job.
ARG BASE=ros:jazzy-ros-base
FROM ${BASE}

RUN apt-get update && apt-get install -y --no-install-recommends git git-lfs rsync iproute2 pipx \
    && git lfs install --system \
    && git config --system --add safe.directory '*'

ENV PATH=/root/.local/bin:${PATH}
