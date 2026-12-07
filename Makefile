.PHONY: build run demo arm clean test
build:
	python3 -m py_compile src/*.py
run:
	python3 src/main.py
demo:
	python3 src/main.py --demo
# Like demo without joint_state_publisher: the RX200 driver (`make arm` there) publishes /joint_states from the real arm.
arm:
	python3 src/main.py --arm
test:
	python3 tests/run_tests.py
clean:
	rm -rf src/__pycache__ tests/__pycache__
