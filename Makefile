.PHONY: test compile d1-flow

compile:
	python3 -m compileall .

d1-flow:
	python3 tools/test_d1_flow.py

test: compile d1-flow
