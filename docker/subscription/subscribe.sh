#!/bin/sh
# One shot: Orion-LD tells QuantumLeap about every change. 409 means it already exists.
set -eu

status=$(curl -s -o /dev/stderr -w '%{http_code}' --retry 10 --retry-delay 3 --retry-connrefused \
  -X POST http://orion-ld:1026/ngsi-ld/v1/subscriptions \
  -H 'Content-Type: application/json' \
  -H 'fiware-service: openiot' \
  -H 'fiware-servicepath: /' \
  -H 'Link: <http://context/ngsi-context.jsonld>; rel="http://www.w3.org/ns/json-ld#context"; type="application/ld+json"' \
  --data @/subscription/quantumleap.json)

echo "subscription status ${status}"
[ "${status}" = "201" ] || [ "${status}" = "409" ]
