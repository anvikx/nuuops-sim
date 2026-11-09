# nuuops-sim

Simulated Omron LD-90 that speaks ARCL over TCP (default port 7171).

## Docker

```sh
docker build -t nuuops-sim:0.1.0 .

# Real time run, ARCL on localhost:7171
docker run --rm -p 7171:7171 -e NUUOPS_SIM_ARCL_PASSWORD=change-me \
  -v nuuops-runs:/app/runs nuuops-sim:0.1.0 --arcl-host 0.0.0.0 \
  --scenario scenarios/goto-arrive.yaml

# Fast check, exits 0 when every check passes
docker run --rm nuuops-sim:0.1.0 --scenario scenarios/goto-arrive.yaml --mode free_run
```

* `--arcl-host 0.0.0.0` is already in the default command. Repeat it when you replace the command, or the server listens on the container loopback only.
* `NUUOPS_SIM_ARCL_PASSWORD` sets the login password. If unset, the dev default applies. Always set it when the port leaves your machine.
* Run logs go to `/app/runs` (volume). Profiles, maps and scenarios are in the image.
* `docker compose -f docker/compose.yaml up sim` starts the simulator beside the FIWARE services.
