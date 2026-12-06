#!/bin/sh
# Make a CA and the rover and base certificates for mutual TLS. Run once on a trusted laptop.
# usage: sh make_certs.sh <ROVER_IP> [OUT_DIR]
# Copy only ca.pem and that machine's own .key and .pem to /etc/rover. Keep ca.key off the rover.
set -e
ROVER_IP="${1:?usage: make_certs.sh <ROVER_IP> [OUT_DIR]}"
mkdir -p "${2:-.}"
cd "${2:-.}"
umask 077
openssl req -x509 -newkey rsa:2048 -nodes -days 365 -subj "/CN=rover-team-ca" \
  -keyout ca.key -out ca.pem
for who in rover base; do
  openssl req -newkey rsa:2048 -nodes -subj "/CN=$who" -keyout "$who.key" -out "$who.csr"
  if [ "$who" = rover ]; then
    san="IP:$ROVER_IP"
    eku="serverAuth,clientAuth"
  else
    san="DNS:base"
    eku="clientAuth,serverAuth"
  fi
  printf "subjectAltName=%s\nextendedKeyUsage=%s\nbasicConstraints=CA:FALSE\n" "$san" "$eku" > "$who.ext"
  openssl x509 -req -in "$who.csr" -CA ca.pem -CAkey ca.key -CAcreateserial \
    -days 365 -extfile "$who.ext" -out "$who.pem"
  rm -f "$who.csr" "$who.ext"
done
echo "made ca.pem rover.key rover.pem base.key base.pem in $(pwd)"
