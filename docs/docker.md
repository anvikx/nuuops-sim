# Docker

```sh
docker build -t nuuops-sim:0.1.0 .

# Real time run, ARCL on localhost:7171
docker run --rm -p 7171:7171 -e NUUOPS_SIM_ARCL_PASSWORD=change-me \
  -v nuuops-runs:/app/runs nuuops-sim:0.1.0 --arcl-host 0.0.0.0 \
  --scenario scenarios/goto-arrive.yaml

# Self test, exits 0 when every check passes
docker run --rm nuuops-sim:0.1.0 --scenario scenarios/goto-arrive.yaml --mode free_run

# Simulator beside the FIWARE services
docker compose -f docker/compose.yaml up sim
```

* The default command is `--arcl-host 0.0.0.0 --scenario scenarios/goto-arrive.yaml`. When you replace the command, give `--arcl-host 0.0.0.0` again, or the server listens on the container loopback only.
* Set `NUUOPS_SIM_ARCL_PASSWORD` whenever the port leaves your machine.
* Run logs go to `/app/runs` (a volume). Profiles, maps and scenarios are in the image.
* `--view` does not work in the container, because it has no display.
