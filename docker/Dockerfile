FROM ros:humble-ros-base-jammy

ARG USERNAME=ros
ARG USER_UID
ARG USER_GID

SHELL ["/bin/bash", "-c"]

RUN groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd \
        --uid "${USER_UID}" \
        --gid "${USER_GID}" \
        --create-home \
        --shell /bin/bash \
        "${USERNAME}" \
    && mkdir -p /workspace \
    && chown "${USERNAME}:${USERNAME}" /workspace

USER ${USERNAME}
WORKDIR /workspace

CMD ["bash"]
