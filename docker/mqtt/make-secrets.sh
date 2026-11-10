#!/usr/bin/env bash
# Writes the broker CA, server certificate and password file to docker/mqtt/secrets/.
# Run once per clone:
#   NUUOPS_SIM_MQTT_USERNAME=... NUUOPS_SIM_MQTT_PASSWORD=... docker/mqtt/make-secrets.sh
# Needs OpenSSL 3 or later (macOS ships LibreSSL: brew install openssl) and docker.
# The secrets folder is in .gitignore: never commit it.
set -euo pipefail

SECRETS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/secrets"
readonly SECRETS_DIR
readonly MOSQUITTO_IMAGE="eclipse-mosquitto:2.0.22"
readonly CERT_DAYS=825
readonly KEY_BITS=3072
# Every name a client can dial: the sim on the host, NuuOps on the host, a container on the
# compose network. With these, the hostname check passes whether or not NuuOps runs it.
readonly SERVER_NAMES="IP:127.0.0.1,DNS:localhost,DNS:mosquitto"

fail() {
  echo "make-secrets: $*" >&2
  exit 1
}

# openssl reports progress on stderr. Show it only when the step fails.
run_quiet() {
  local output
  if ! output="$("$@" 2>&1)"; then
    echo "${output}" >&2
    fail "$1 failed"
  fi
}

# A half written folder would block the next run (see check_inputs), so remove it on failure.
remove_on_failure() {
  local status=$?
  if (( status != 0 )) && [[ -n "${IS_DIR_CREATED:-}" ]]; then
    rm -rf "${SECRETS_DIR}"
  fi
  exit "${status}"
}

check_inputs() {
  [[ -n "${NUUOPS_SIM_MQTT_USERNAME:-}" ]] || fail "set NUUOPS_SIM_MQTT_USERNAME"
  [[ -n "${NUUOPS_SIM_MQTT_PASSWORD:-}" ]] || fail "set NUUOPS_SIM_MQTT_PASSWORD"
  # -noenc is OpenSSL 3. LibreSSL refuses it.
  [[ "$(openssl version)" =~ ^OpenSSL\ [3-9]\. ]] || fail "needs OpenSSL 3 or later on PATH"
  command -v docker >/dev/null || fail "needs docker for mosquitto_passwd"
  # Do not overwrite: a new CA breaks every client that trusts the old one.
  [[ ! -e "${SECRETS_DIR}" ]] || fail "${SECRETS_DIR} exists, delete it to make new secrets"
}

make_ca() {
  run_quiet openssl req -x509 -newkey "rsa:${KEY_BITS}" -noenc -days "${CERT_DAYS}" \
    -subj "/CN=nuuops-sim local MQTT CA" \
    -addext "basicConstraints=critical,CA:TRUE" \
    -addext "keyUsage=critical,keyCertSign,cRLSign" \
    -keyout "${SECRETS_DIR}/ca.key" -out "${SECRETS_DIR}/ca.crt"
}

make_server_cert() {
  local extensions="${SECRETS_DIR}/server.ext"
  cat > "${extensions}" <<EXT
basicConstraints=critical,CA:FALSE
keyUsage=critical,digitalSignature,keyEncipherment
extendedKeyUsage=serverAuth
subjectAltName=${SERVER_NAMES}
authorityKeyIdentifier=keyid
subjectKeyIdentifier=hash
EXT
  run_quiet openssl req -new -newkey "rsa:${KEY_BITS}" -noenc -subj "/CN=mosquitto" \
    -keyout "${SECRETS_DIR}/server.key" -out "${SECRETS_DIR}/server.csr"
  run_quiet openssl x509 -req -in "${SECRETS_DIR}/server.csr" -days "${CERT_DAYS}" \
    -CA "${SECRETS_DIR}/ca.crt" -CAkey "${SECRETS_DIR}/ca.key" -CAcreateserial \
    -extfile "${extensions}" -out "${SECRETS_DIR}/server.crt"
  # The broker mounts this folder, so the CA key must not stay in it. A new server certificate
  # means a new CA: delete the folder and run this script again.
  rm -f "${SECRETS_DIR}/server.csr" "${extensions}" "${SECRETS_DIR}/ca.srl" "${SECRETS_DIR}/ca.key"
}

make_password_file() {
  # The password goes in on stdin, not as an argument, so ps never shows it.
  printf '%s\n%s\n' "${NUUOPS_SIM_MQTT_PASSWORD}" "${NUUOPS_SIM_MQTT_PASSWORD}" \
    | docker run --rm -i --user "$(id -u):$(id -g)" -v "${SECRETS_DIR}:/secrets" \
      "${MOSQUITTO_IMAGE}" mosquitto_passwd -c /secrets/passwd "${NUUOPS_SIM_MQTT_USERNAME}" \
      >/dev/null
}

main() {
  check_inputs
  trap remove_on_failure EXIT
  mkdir -m 700 "${SECRETS_DIR}"
  IS_DIR_CREATED=1
  make_ca
  make_server_cert
  make_password_file
  chmod 600 "${SECRETS_DIR}/server.key" "${SECRETS_DIR}/passwd"
  echo "make-secrets: wrote ${SECRETS_DIR}"
}

main "$@"
