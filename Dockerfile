ARG DEFAULT_PLATFORM=linux/arm64
FROM --platform=${DEFAULT_PLATFORM} ubuntu:24.04
LABEL Description="Build environment"

# Standard key=value syntax fixes the LegacyKeyValueFormat warning
ENV HOME=/root
# Prefer the versioned LLVM installation for editor tools and interactive commands.
ENV PATH="/usr/lib/llvm-18/bin:${PATH}"

SHELL ["/bin/bash", "-c"]

# Pure system dependencies - keeping python3-pip for Headroom
RUN apt-get update && apt-get -y --no-install-recommends install \
    build-essential \
    clang-18 \
    clang-format-18 \
    clang-tidy-18 \
    clangd-18 \
    cmake \
    doxygen \
    graphviz \
    octave \
    gdb \
    wget \
    git \
    gh \
    ca-certificates \
    python3 \
    python3-dev \
    python3-pip \
    lcov \
    curl \
    ripgrep \
    && rm -rf /var/lib/apt/lists/*
