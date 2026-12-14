#!/bin/sh
# Make a CA and the rover and base certificates for mutual TLS. Run once on a trusted laptop.
# usage: sh make_certs.sh <SITE_YAML|ROVER_IP> [OUT_DIR]
# With a site file the rover certificate names every rover computer, so the gateway role can move without new
# keys; the one base certificate serves whichever base computer is the gateway.
# Copy only ca.pem and that machine's own .key and .pem to /etc/rover. Keep ca.key off the rover.
set -e
WHERE="${1:?usage: make_certs.sh <SITE_YAML|ROVER_IP> [OUT_DIR]}"
CA_DAYS=3650 # ten years
DAYS=1095 # three years: the link refuses to come up after this, so note the date printed below
if [ -f "$WHERE" ]; then
  IPS="$(python3 "$(dirname "$0")/site_config.py" --site "$WHERE" ips rover)"
else
  IPS="$WHERE"
fi
ROVER_SAN="$(echo "$IPS" | tr ' ' '\n' | sed 's/^/IP:/' | paste -sd, -)"
mkdir -p "${2:-.}"
cd "${2:-.}"
umask 077
openssl req -x509 -newkey rsa:2048 -nodes -days "$CA_DAYS" -subj "/CN=rover-team-ca" \
  -keyout ca.key -out ca.pem
for who in rover base; do
  openssl req -newkey rsa:2048 -nodes -subj "/CN=$who" -keyout "$who.key" -out "$who.csr"
  if [ "$who" = rover ]; then
    san="$ROVER_SAN"
    eku="serverAuth,clientAuth"
  else
    san="DNS:base"
    eku="clientAuth,serverAuth"
  fi
  printf "subjectAltName=%s\nextendedKeyUsage=%s\nbasicConstraints=CA:FALSE\n" "$san" "$eku" > "$who.ext"
  openssl x509 -req -in "$who.csr" -CA ca.pem -CAkey ca.key -CAcreateserial \
    -days "$DAYS" -extfile "$who.ext" -out "$who.pem"
  rm -f "$who.csr" "$who.ext"
done
echo "made ca.pem rover.key rover.pem ($ROVER_SAN) base.key base.pem in $(pwd)"
echo "the certificates are valid until $(openssl x509 -noout -enddate -in rover.pem | cut -d= -f2)"
