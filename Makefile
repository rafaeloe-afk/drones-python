.PHONY: setup instances run exp clean

setup:
	pip install numpy matplotlib

instances:
	python experiments/generate_instances.py

run:
	python main.py --instance data/inst_10.json --algo all

exp:
	python -m experiments.run_experiments

clean:
	rm -rf results/*.png results/*.csv
