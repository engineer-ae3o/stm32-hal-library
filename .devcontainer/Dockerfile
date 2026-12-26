FROM node:24-trixie-slim AS base

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ca-certificates wget git gcc g++ binutils make python3 python3-pip \
      gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi netcat-openbsd \
      libstdc++-arm-none-eabi-newlib gdb-multiarch openocd ccache python3-lxml \
 && rm -rf /var/lib/apt/lists/* \
 && git clone https://github.com/bnahill/PyCortexMDebug /root/.gdb-scripts/PyCortexMDebug \
 && git -C /root/.gdb-scripts/PyCortexMDebug checkout ce371500500a9168729f04b9dcad5f84440deadd

FROM base AS tools
ARG CMAKE_VERSION=4.5.1
ARG NINJA_VERSION=1.13.2
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --break-system-packages --resume-retries 10 --retries 10 --timeout 60 \
      "cmake==${CMAKE_VERSION}" "ninja==${NINJA_VERSION}"

FROM tools AS cppcheck
ARG CPPCHECK_VERSION=2.23.0
WORKDIR /tmp
RUN wget -qO- https://github.com/cppcheck-opensource/cppcheck/archive/refs/tags/${CPPCHECK_VERSION}.tar.gz | tar xz \
 && cmake -S cppcheck-${CPPCHECK_VERSION} -B b -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DUSE_MATCHCOMPILER=ON -DCMAKE_INSTALL_PREFIX=/opt/cppcheck \
 && cmake --build b --target cppcheck \
 && cmake --install b

FROM tools AS final
ARG CLANG_FORMAT_VERSION=23
RUN mkdir -p /etc/apt/keyrings \
 && wget -qO /etc/apt/keyrings/apt.llvm.org.asc https://apt.llvm.org/llvm-snapshot.gpg.key \
 && echo "deb [signed-by=/etc/apt/keyrings/apt.llvm.org.asc] https://apt.llvm.org/trixie/ llvm-toolchain-trixie-${CLANG_FORMAT_VERSION} main" \
      > /etc/apt/sources.list.d/llvm.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends clang-format-${CLANG_FORMAT_VERSION} \
 && ln -s /usr/bin/clang-format-${CLANG_FORMAT_VERSION} /usr/local/bin/clang-format \
 && rm -rf /var/lib/apt/lists/*
COPY --from=cppcheck /opt/cppcheck /opt/cppcheck
RUN ln -s /opt/cppcheck/bin/cppcheck /usr/local/bin/cppcheck \
 && printf 'int main(void) { return 0; }\n' > /tmp/smoke.c \
 && cppcheck --error-exitcode=1 /tmp/smoke.c \
 && rm /tmp/smoke.c
