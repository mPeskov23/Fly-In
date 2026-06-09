install:
	uv sync

run:
	uv run python3 main.py

debug:
	uv run pdb python3 main.py

clean:
	rm -rf __pycache__
	rm -rf .mypy_cache

lint:
	flake8 .
	mypy . --warn-return-any --warn-unused-ignores --ignore-missing-imports \
	--disallow-untyped-defs --check-untyped-defs

lint-strict:
	flake8 .
	mypy . --strict
