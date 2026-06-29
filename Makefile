MAP ?= maps/easy/01_linear_path.txt

install:
	uv sync

run:
	uv run python3 main.py $(MAP)

run-no-gui:
	uv run python3 main.py $(MAP) --no-gui

debug:
	uv run python3 -m pdb main.py $(MAP)

clean:
	rm -rf __pycache__
	rm -rf .mypy_cache
	find . -type d -name "__pycache__" -exec rm -rf {} +

lint:
	flake8 .
	mypy . --warn-return-any --warn-unused-ignores --ignore-missing-imports \
	--disallow-untyped-defs --check-untyped-defs

lint-strict:
	flake8 .
	mypy . --strict
