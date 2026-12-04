.PHONY: check test build
check:
	python3 tools/check_repo.py
test:
	python3 -m unittest discover -s tests -v
build:
	colcon build --symlink-install
