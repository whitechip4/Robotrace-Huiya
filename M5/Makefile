.PHONY: build build-loopback build-baud-test test versions
build:
	pio run
	cp /opt/platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin .pio/build/stickc-plus2/boot_app0.bin
build-loopback:
	pio run -e stickc-plus2-loopback
	cp /opt/platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin .pio/build/stickc-plus2-loopback/boot_app0.bin
build-baud-test:
	pio run -e stickc-plus2-baud-test
	cp /opt/platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin .pio/build/stickc-plus2-baud-test/boot_app0.bin
test:
	mkdir -p build
	g++-12 -std=c++11 -Wall -Wextra -Werror -Iinclude test/core_test.cpp -o build/core_test
	./build/core_test
	g++-12 -std=c++11 -Wall -Wextra -Werror -DM5_DEBUG_BAUD_TEST=1 -Iinclude test/baud_test.cpp -o build/baud_test
	./build/baud_test
	python -m unittest discover -s tests -v
	python -m unittest discover -s tools/diagnostics -p test_speed_probe.py -v
versions:
	python --version
	pio --version
	g++-12 --version
	make --version
