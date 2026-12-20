FROM debian:12.9-slim@sha256:12c396bd585df7ec21d5679bb6a83d4878bc4415ce926c9e5ea6426d23c60bdc

# Freeze the complete dependency repository, not only the compiler package.
RUN rm -f /etc/apt/sources.list.d/debian.sources \
    && printf '%s\n' 'deb [check-valid-until=no] http://snapshot.debian.org/archive/debian/20250224T000000Z bookworm main' > /etc/apt/sources.list \
    && apt-get -o Acquire::Retries=3 update \
    && apt-get install -y --no-install-recommends \
       gcc-arm-none-eabi=15:12.2.rel1-1 \
       binutils-arm-none-eabi=2.40-2+18+b1 \
       libnewlib-arm-none-eabi=3.3.0-1.3+deb12u1 \
       libnewlib-dev=3.3.0-1.3+deb12u1 \
       make=4.3-4.1 \
       openocd=0.12.0-1 \
       gcc-12=12.2.0-14 \
       libc6-dev=2.36-9+deb12u9 \
       libasan8=12.2.0-14 \
       libubsan1=12.2.0-14 \
       python3=3.11.2-1+b1 \
       python3-serial=3.5-1.1 \
    && rm -rf /var/lib/apt/lists/* \
    && dpkg-query -W > /toolchain-packages.txt

ENV LC_ALL=C TZ=UTC SOURCE_DATE_EPOCH=1790982000
WORKDIR /workspace
CMD ["make", "-f", "toolchain/project.mk", "-j2"]
