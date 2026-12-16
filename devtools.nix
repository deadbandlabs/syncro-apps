{ pkgs }:
let
  # Run daemon in the foreground from /tmp (service stopped first)
  mkDeploy = name: bin: unit: pkgs.writeShellScriptBin name ''
    set -euo pipefail
    nix build
    ssh syncro 'systemctl stop ${unit} 2>/dev/null; killall ${bin} 2>/dev/null; true'
    scp -O result/bin/${bin} syncro:/tmp
    exec ssh -t syncro /tmp/${bin} "$@"
  '';
in
{
  deploy = mkDeploy "deploy" "cogboxd" "syncro-app";
  deploy-cogboxd = mkDeploy "deploy-cogboxd" "cogboxd" "syncro-app";
  deploy-tierodd = mkDeploy "deploy-tierodd" "tierodd" "syncro-app";
  deploy-xferd = mkDeploy "deploy-xferd" "xferd" "xferd";

  deploy-tty = pkgs.writeShellScriptBin "deploy-tty" ''
    set -euo pipefail

    DEV="''${SERIAL_DEV:-/dev/ttyUSB0}"
    BAUD=921600
    BIN_NAME="''${BIN_NAME:-cogboxd}"
    BIN=result/bin/$BIN_NAME

    nix build
    LOCAL_MD5=$(md5sum "$BIN" | cut -d' ' -f1)

    flush() { dd if="$DEV" of=/dev/null bs=4096 count=1 iflag=nonblock 2>/dev/null || true; }

    stty -F "$DEV" $BAUD raw -echo -hupcl cs8; flush
    if ! DEV="$DEV" ${pkgs.expect}/bin/expect -c '
        set timeout 2; log_user 0
        spawn -open [open $env(DEV) r+]
        send "\r"
        expect {
            "login:" { send "root\r"; expect -re {[#$]} }
            -re {[#$]} {}
            timeout { exit 1 }
        }
    '; then
        echo ">> Falling back to 115200"
        stty -F "$DEV" 115200 raw -echo -hupcl cs8
        DEV="$DEV" ${pkgs.expect}/bin/expect -c '
            set timeout 5; log_user 0
            spawn -open [open $env(DEV) r+]
            send "\r"; sleep 0.3; send "\r"
            expect {
                "login:" { send "root\r"; expect -re {[#$]} }
                -re {[#$]} {}
                timeout { send "\r"; expect -re {[#$]} }
            }
        '
        exec 3<>"$DEV"
        printf 'stty -F /dev/console %s\r\n' "$BAUD" >&3
        sleep 0.3; exec 3>&-
        stty -F "$DEV" $BAUD raw -echo -hupcl cs8; flush
    fi
    echo ">> Connected at $BAUD"

    exec 3<>"$DEV"
    printf 'systemctl stop syncro-app 2>/dev/null; killall %s 2>/dev/null; true\r' "$BIN_NAME" >&3
    sleep 0.5; flush
    printf 'stty -echo\r' >&3; sleep 0.3; flush
    printf 'md5sum /tmp/%s 2>/dev/null || echo NO_FILE\r' "$BIN_NAME" >&3

    REMOTE_MD5=""
    deadline=$((SECONDS + 3))
    while [[ $SECONDS -lt $deadline ]]; do
        read -r -t 1 line <&3 || continue
        line="''${line%%$'\r'}"
        [[ "$line" =~ ^[0-9a-f]{32} ]] && REMOTE_MD5="''${line%% *}" && break
        [[ "$line" == "NO_FILE" ]] && break
    done

    if [[ "$REMOTE_MD5" == "$LOCAL_MD5" ]]; then
        echo ">> Binary unchanged, skipping transfer"
    else
        echo ">> Transferring $(du -h "$BIN" | cut -f1) via ZMODEM"
        printf 'cd /tmp && rz -b -y\r' >&3; sleep 1; exec 3>&-
        ${pkgs.lrzsz}/bin/sz -b "$BIN" > "$DEV" < "$DEV"
        echo ">> Transfer done"
        exec 3<>"$DEV"
    fi

    printf 'stty echo\r' >&3; sleep 0.1
    printf 'chmod +x /tmp/%s && /tmp/%s %s\r' "$BIN_NAME" "$BIN_NAME" "$*" >&3
    exec 3>&-

    echo ">> Launching $BIN_NAME (Ctrl-C to stop)"
    trap 'printf "\x03" > "$DEV"; kill $! 2>/dev/null; wait $! 2>/dev/null' EXIT
    cat < "$DEV" &
    wait $!
  '';
}
