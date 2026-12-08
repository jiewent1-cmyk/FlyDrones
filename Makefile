.PHONY: install dev test lint gates brains

install:
	pip install -e ".[vision,mavlink]"

dev:
	pip install -e ".[dev,vision,mavlink]"

test:
	pytest -q

lint:
	ruff check .

brains:  # MiniFly brain files used by the configs in ecps295/minifly
	cd ecps295 && for v in v3 v4 v5 v5g; do PYTHONPATH=../src:. python my_minifly.py $$v --out minifly/minifly_$$v.npz; done

gates:  # fast-twin sensory / smoke / anchor gates (ecps295/rl/gates.py)
	cd ecps295 && PYTHONPATH=../src:. python -m rl.gates all --config minifly/v3_2.yaml
