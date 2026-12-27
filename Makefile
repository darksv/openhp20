TARGET := thumbv7em-none-eabihf
ELF    := target/$(TARGET)/release/hp20-fw
BIN    := build/openhp20.bin
ATK    := build/openhp20.atk

.PHONY: test fmt clippy build build-usb clean

test:
	cargo test -p hp20-core

fmt:
	cargo fmt --all

clippy:
	cargo clippy -p hp20-core --all-targets --all-features -- -D warnings
	cargo clippy -p hp20-hal --target $(TARGET) -- -D warnings
	cargo clippy -p hp20-fw --target $(TARGET) -- -D warnings

build:
	cargo build -p hp20-fw --bin hp20-fw --release --target $(TARGET)
	mkdir -p build
	llvm-objcopy -O binary --gap-fill 0xFF $(ELF) $(BIN)
	python3 tools/hp20_tool.py pack $(BIN) $(ATK) --hw-ver 10 --app-ver 19
	python3 tools/hp20_tool.py inspect $(ATK)

build-usb:
	cargo build -p hp20-fw --bin usb_console --release --target $(TARGET)
	mkdir -p build
	llvm-objcopy -O binary --gap-fill 0xFF target/$(TARGET)/release/usb_console build/usb_console.bin
	python3 tools/hp20_tool.py pack build/usb_console.bin build/usb_console.atk --hw-ver 10 --app-ver 19
	python3 tools/hp20_tool.py inspect build/usb_console.atk

clean:
	cargo clean
	rm -rf build
