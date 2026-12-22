FROM debian:bookworm

# uv from the official distroless image (statically linked, needs no Python)
COPY --from=ghcr.io/astral-sh/uv:0.13.12 /uv /uvx /usr/local/bin/

# No apt cmake on purpose. Zephyr 4.5 uses cmake from the venv on PATH.
# xz-utils: tar --xz used by SDK and west downloads.
# wget: the Zephyr SDK setup.sh downloads toolchains with wget.
# gdb: runner configuration records gdb's path at CMake configure time.
RUN apt-get update && apt-get install -y --no-install-recommends \
      git ca-certificates ninja-build gperf xz-utils wget gdb ripgrep less nano \
      device-tree-compiler pkg-config file make gcc g++ libc6-dev \
 && rm -rf /var/lib/apt/lists/*

# Zephyr 4.x tooling runs on Python 3.12. Debian 12 ships 3.11.
ENV UV_PYTHON_INSTALL_DIR=/opt/python
RUN uv python install 3.12

ENV VIRTUAL_ENV=/opt/venv
ENV PATH="$VIRTUAL_ENV/bin:$PATH"

# Keep cmake below 4. hal_espressif on Zephyr 4.5 requires esptool>=5.3.0 and
# Zephyr's CMake calls the `esptool` entry point directly, so install it here.
RUN uv venv "$VIRTUAL_ENV" --python 3.12 \
 && uv pip install west "cmake>=3.28,<4" "esptool>=5.3.0"

# Python modules Zephyr's tooling imports, matching the mounted Zephyr version.
COPY zephyrproject/zephyr/scripts/requirements*.txt /opt/requirements/
RUN uv pip install --requirements /opt/requirements/requirements.txt

# Default to the Zephyr SDK toolchain for cross builds. native_sim still
# selects the host compiler on its own.
ENV ZEPHYR_TOOLCHAIN_VARIANT=zephyr

# Debian's /etc/profile resets PATH for login shells, which would hide the venv.
RUN printf 'export VIRTUAL_ENV=/opt/venv\nexport PATH="$VIRTUAL_ENV/bin:$PATH"\n' \
      > /etc/profile.d/venv.sh \
 && printf '\n# uv venv (keeps west reachable in interactive shells)\nexport VIRTUAL_ENV=/opt/venv\nexport PATH="$VIRTUAL_ENV/bin:$PATH"\n' \
      >> /root/.bashrc

COPY entrypoint.sh /usr/local/bin/entrypoint.sh
COPY sdk-env.sh /usr/local/bin/sdk-env.sh
RUN chmod +x /usr/local/bin/entrypoint.sh /usr/local/bin/sdk-env.sh \
 && printf '. /usr/local/bin/sdk-env.sh\n' > /etc/profile.d/sdk-env.sh

WORKDIR /work/zephyrproject
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
