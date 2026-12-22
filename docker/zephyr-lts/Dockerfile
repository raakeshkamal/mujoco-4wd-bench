FROM debian:bookworm

# uv from the official distroless image (statically linked, needs no Python)
COPY --from=ghcr.io/astral-sh/uv:0.13.12 /uv /uvx /usr/local/bin/

# NOTE: no apt cmake on purpose. Debian 12 ships 3.25, Zephyr needs >= 3.28.
# cmake comes from PyPI into the venv so it always wins on PATH.
# xz-utils: "west sdk install" unpacks the SDK with tar --xz, and tar
# shells out to a separate xz binary. Without it the extract dies at once.
# wget: the SDK's own setup.sh uses it to fetch the GNU toolchains.
# gdb: the native runner (west debug / west flash on native_sim) records
# gdb's path in runners.yaml at CMake configure time. Without gdb in the
# image, every fresh --rm container breaks west debug again, because
# apt installs from the previous container die with that container.
# ripgrep: the rg search tool, used across the Zephyr tree.
RUN apt-get update && apt-get install -y --no-install-recommends \
      git ca-certificates ninja-build gperf xz-utils wget gdb ripgrep less nano \
      device-tree-compiler pkg-config file make gcc g++ libc6-dev \
 && rm -rf /var/lib/apt/lists/*

# Zephyr 4.5 requires Python >= 3.12 (west's build.py calls
# PurePath.relative_to(walk_up=True), added in 3.12). Debian 12 ships 3.11.
ENV UV_PYTHON_INSTALL_DIR=/opt/python
RUN uv python install 3.12

ENV VIRTUAL_ENV=/opt/venv
ENV PATH="$VIRTUAL_ENV/bin:$PATH"

# cmake pinned below 4: Zephyr 4.5 supports it, but some module CMakeLists
# in the tree still use pre-3.5 compatibility, which CMake 4 removed.
RUN uv venv "$VIRTUAL_ENV" --python 3.12 \
 && uv pip install west "cmake>=3.28,<4"

# Every Python module Zephyr's tooling imports: west build, twister, flash, the
# runners, and the sdk command. Without these "west build" dies part way in
# with ModuleNotFoundError (jsonschema, patool, ...). Copied out of the mounted
# tree so they always match the Zephyr version in use.
COPY zephyrproject/zephyr/scripts/requirements*.txt /opt/requirements/
RUN uv pip install --requirements /opt/requirements/requirements.txt

# Default to the Zephyr toolchain so hardware boards (nrf52840dk) find the
# SDK. native_sim/native/64 still builds with the host compiler: the posix
# arch selects it on its own. entrypoint.sh only fills this in when unset,
# so an explicit -e ZEPHYR_TOOLCHAIN_VARIANT=host still wins.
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
