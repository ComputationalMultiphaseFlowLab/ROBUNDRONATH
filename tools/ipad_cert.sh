#!/bin/bash
# ipad_cert.sh: the certificate for the iPad app (connectivity/web_remote.h), once per Mac:
#   tools/ipad_cert.sh            makes ~/ROBU_runs/ipad/ (does nothing if it is there already)
#   tools/ipad_cert.sh --renew    makes a new one (after 825 days, or if the Mac's name changed): install it
#                                 on the iPad again
# robu-ipad.crt goes on the iPad (AirDrop). It is public. server.key stays on this Mac.
# The key that signed them is deleted at once, so nobody can ever make another certificate the iPad
# would trust; and robu-ipad.crt is good for this Mac's name and local addresses only.
set -euo pipefail
umask 077
dir="${ROBU_RUNS:-$HOME/ROBU_runs}/ipad"
name="$(scutil --get LocalHostName).local"
if [ -f "$dir/server.crt" ] && [ "${1:-}" != "--renew" ]; then
    echo "The certificate is there already: $dir/robu-ipad.crt (--renew makes a new one)"
    exit 0
fi
mkdir -p "$dir"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
ip="$(ipconfig getifaddr en0 || true)"
cat > "$tmp/ca.cnf" <<END
[req]
distinguished_name = dn
x509_extensions = ca
prompt = no
[dn]
CN = ROBU remote ($name)
[ca]
basicConstraints = critical, CA:TRUE, pathlen:0
keyUsage = critical, keyCertSign, cRLSign
subjectKeyIdentifier = hash
nameConstraints = critical, permitted;DNS:$name, permitted;IP:10.0.0.0/255.0.0.0, permitted;IP:172.16.0.0/255.240.0.0, permitted;IP:192.168.0.0/255.255.0.0
END
cat > "$tmp/server.cnf" <<END
[req]
distinguished_name = dn
prompt = no
[dn]
CN = $name
[server]
basicConstraints = critical, CA:FALSE
keyUsage = critical, digitalSignature
extendedKeyUsage = serverAuth
authorityKeyIdentifier = keyid
subjectAltName = DNS:$name${ip:+, IP:$ip}
END
openssl ecparam -name prime256v1 -genkey -noout -out "$tmp/ca.key"
openssl req -x509 -new -sha256 -days 825 -key "$tmp/ca.key" -config "$tmp/ca.cnf" -out "$tmp/ca.crt"
openssl ecparam -name prime256v1 -genkey -noout -out "$tmp/server.key"
openssl req -new -sha256 -key "$tmp/server.key" -config "$tmp/server.cnf" -out "$tmp/server.csr"
openssl x509 -req -sha256 -days 824 -in "$tmp/server.csr" -CA "$tmp/ca.crt" -CAkey "$tmp/ca.key" \
    -set_serial "0x$(openssl rand -hex 15)" -extfile "$tmp/server.cnf" -extensions server -out "$tmp/server.crt" 2>/dev/null
openssl verify -CAfile "$tmp/ca.crt" "$tmp/server.crt" >/dev/null
mv "$tmp/server.key" "$tmp/server.crt" "$dir/"
mv "$tmp/ca.crt" "$dir/robu-ipad.crt"
echo "$name" > "$dir/name.txt"
chmod 644 "$dir/robu-ipad.crt"
cat <<END
Made $dir/robu-ipad.crt (for $name)
On the iPad, once:
  1. AirDrop robu-ipad.crt to the iPad
  2. Settings > General > VPN & Device Management: install "ROBU remote"
  3. Settings > General > About > Certificate Trust Settings: turn it on
  4. with rc_remote3 running, open https://$name:8443 in Safari
  5. Share > Add to Home Screen; open ROBU there and enter the code rc_remote3 prints
END
