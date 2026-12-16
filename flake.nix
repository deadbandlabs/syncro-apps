{
  description = "syncro-apps: Syncro device apps (cogbox) and xferd";

  # Prebuilt dbl-buildroot toolchain from cachix
  # Only top-level flake nixConfig applies
  nixConfig = {
    extra-substituters = [ "https://deadbandlabs.cachix.org" ];
    extra-trusted-public-keys = [
      "deadbandlabs.cachix.org-1:AizLR4DbQ0dbgsuZ0Dv+11iAc8N8JVuXjysDjihY0no="
    ];
  };

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixpkgs-unstable";
    fenix = {
      url = "github:nix-community/fenix";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    # Buildroot SDK (cross gcc + glibc sysroot)
    # SDK gcc links Rust binaries, matching device image glibc
    # Also insecure test key for app-debug
    dbl-buildroot.url = "github:deadbandlabs/dbl-buildroot";
  };

  outputs = { self, nixpkgs, fenix, dbl-buildroot }:
    let
      system = "x86_64-linux";
      target = "armv7-unknown-linux-gnueabihf";

      # Env pointing cargo's linker at SDK gcc (see .cargo/config.toml)
      linkerEnv = "CARGO_TARGET_ARMV7_UNKNOWN_LINUX_GNUEABIHF_LINKER";

      version = (builtins.fromTOML (builtins.readFile ./Cargo.toml)).workspace.package.version;
      appVersion =
        let
          rev = self.rev or null;
          dirtyRev = self.dirtyRev or null;
          short = s: builtins.substring 0 7 s;
        in
        if rev != null then short rev
        else if dirtyRev != null then short dirtyRev + "-dirty"
        else "dirty";

      # Stable Rust host compiler (rustc, target libc from SDK)
      rustToolchainFor = system: fenix.packages.${system}.combine [
        fenix.packages.${system}.stable.cargo
        fenix.packages.${system}.stable.rustc
        fenix.packages.${system}.stable.clippy
        fenix.packages.${system}.targets.${target}.stable.rust-std
        fenix.packages.${system}.stable.rustfmt
      ];

      # One app runs per board, rootfs built-in chosen by mkOsOverlay { app }
      # App sysext (mkApp) installed by RAUC replaces built-in app
      # Every app installs its unit as syncro-app.service
      # and a USB gadget hook as /usr/lib/syncro/gadget-functions
      # Sysext copy shadows built-in, only one daemon enabled
      apps = {
        cogbox = {
          bin = "cogboxd";
          unit = ./apps/cogbox/cogboxd.service;
          gadget = ./apps/cogbox/gadget-functions;
        };
        tierod = {
          bin = "tierodd";
          unit = ./apps/tierod/tierodd.service;
          gadget = ./apps/tierod/gadget-functions;
        };
      };
      appFor = app: apps.${app} or (throw
        "syncro-apps: unknown app '${app}' (known: ${builtins.concatStringsSep ", " (builtins.attrNames apps)})");
      appBins = map (a: a.bin) (builtins.attrValues apps);

      # Links against caller's Buildroot SDK, binary glibc matches its images
      mkWorkspace = { pkgs, sdk }:
        let
          rustToolchain = rustToolchainFor pkgs.stdenv.hostPlatform.system;
          bins = toString ([ "xferd" ] ++ appBins);
        in
        # NB: Not buildRustPackage
        # Its cargoBuildHook `--target <host>` overrides .cargo/config.toml armv7 target
        # cargoSetupHook only sets up vendored deps
        # Plain `cargo build` uses .cargo/config.toml target + SDK linker from env
        pkgs.stdenv.mkDerivation {
          pname = "syncro-apps";
          inherit version;
          src = ./.;
          # syncro-protocol hash must match version used by syncro-simhub-plugin
          cargoDeps = pkgs.rustPlatform.importCargoLock {
            lockFile = ./Cargo.lock;
            outputHashes = {
              "syncro-protocol-0.8.0" = "sha256-HRXwKmFZIT6wwHgo1d8f7tCmR3rj6QATFUXRqOj5c0s=";
              # evdev git rev pin (Damper/Inertia condition payload)
              "evdev-0.13.2" = "sha256-7gEbgWoV3bt1uTE7LeCpESwMvBKS99e4C7tttPRvM88=";
            };
          };
          nativeBuildInputs = [ rustToolchain pkgs.rustPlatform.cargoSetupHook pkgs.upx ];
          "${linkerEnv}" = "${sdk}/bin/arm-buildroot-linux-gnueabihf-gcc";
          buildPhase = ''
            runHook preBuild
            cargo build --release --offline
            for b in ${bins}; do upx --best target/${target}/release/$b; done
            runHook postBuild
          '';
          installPhase = ''
            runHook preInstall
            for b in ${bins}; do
              install -Dm755 target/${target}/release/$b $out/bin/$b
            done
            runHook postInstall
          '';
        };

      appFiles = pkgs: ws: app:
        let a = appFor app;
        in ''
          install -Dm755 ${ws}/bin/${a.bin} $out/usr/bin/${a.bin}
          install -Dm644 ${a.unit} $out/usr/lib/systemd/system/syncro-app.service
          install -Dm755 ${a.gadget} $out/usr/lib/syncro/gadget-functions
          install -Dm644 ${pkgs.writeText "app-release.${app}" ''
            NAME=${app}
            VERSION=${appVersion}
          ''} $out/usr/lib/syncro/app-release
        '';

      # Rootfs overlay with xferd (OS-owned) + built-in app
      # stdenvNoCC.mkDerivation with source phases off, not runCommand
      # Some CI runners skip runCommand fast path and run unpackPhase
      # dontUnpack/dontConfigure/dontBuild no-op it for identical cold builds
      mkOsOverlay = { pkgs, sdk, app }:
        let ws = mkWorkspace { inherit pkgs sdk; };
        in pkgs.stdenvNoCC.mkDerivation {
          name = "syncro-rootfs-overlay-${app}";
          dontUnpack = true;
          dontConfigure = true;
          dontBuild = true;
          # Binaries already fixed up in workspace drv
          # No fixupPhase strip/patchelf on copied UPX-packed binaries
          dontFixup = true;
          installPhase = ''
            runHook preInstall
            install -Dm755 ${ws}/bin/xferd $out/usr/bin/xferd
            install -Dm644 ${./xferd/xferd.service} $out/usr/lib/systemd/system/xferd.service
            install -Dm755 ${./xferd/xferd-install} $out/usr/lib/syncro/xferd-install
            install -Dm644 ${./xferd/xferd-install.service} $out/usr/lib/systemd/system/xferd-install.service
            install -Dm644 ${./xferd/xferd-install.path} $out/usr/lib/systemd/system/xferd-install.path
            ${appFiles pkgs ws app}
            mkdir -p $out/etc/systemd/system/multi-user.target.wants
            for u in xferd.service syncro-app.service xferd-install.path; do
              ln -s ../../../../usr/lib/systemd/system/$u \
                $out/etc/systemd/system/multi-user.target.wants/$u
            done
            runHook postInstall
          '';
        };

      # systemd-sysext app image installed by RAUC, enablement in rootfs
      # No xferd (OS-owned)
      # Signing runs outside nix sandbox, keys stay out of store
      # Usage
      #   mk<app>-app --out DIR --sysext-key K --sysext-cert C \
      #     --rauc-key K --rauc-cert C [--sysext-key-source engine:pkcs11]
      # Keys may be PKCS#11 URIs
      # sysextLevel must equal SYSEXT_LEVEL in target Syncro-OS /usr/lib/os-release
      mkApp = { pkgs, sdk, app, sysextLevel ? 1, compatible ? "syncro" }:
        let
          ws = mkWorkspace { inherit pkgs sdk; };
          tree = pkgs.stdenvNoCC.mkDerivation {
            name = "${app}-app-tree";
            dontUnpack = true;
            dontConfigure = true;
            dontBuild = true;
            dontFixup = true;
            installPhase = ''
              ${appFiles pkgs ws app}
              mkdir -p $out/usr/lib/extension-release.d
              # Ask systemd-sysext to daemon-reload after merge/unmerge
              printf 'ID=syncro-os\nSYSEXT_LEVEL=%s\nEXTENSION_RELOAD_MANAGER=1\n' ${toString sysextLevel} \
                > $out/usr/lib/extension-release.d/extension-release.app
            '';
          };
          # app.raw matches image name on device
          manifest = pkgs.writeText "manifest.raucm" ''
            [update]
            compatible=${compatible}
            version=${appVersion}

            [bundle]
            format=verity

            [image.apps/app]
            filename=app.raw
          '';
        in
        pkgs.writeShellApplication {
          name = "mk${app}-app";
          runtimeInputs = [ pkgs.coreutils pkgs.squashfsTools ];
          passthru = { inherit tree; };
          text = ''
            out="" skey="" scrt="" ssrc=file rkey="" rcrt=""
            while [ $# -gt 0 ]; do
              case $1 in
                --out) out=$2 ;;
                --sysext-key) skey=$2 ;;
                --sysext-cert) scrt=$2 ;;
                --sysext-key-source) ssrc=$2 ;;
                --rauc-key) rkey=$2 ;;
                --rauc-cert) rcrt=$2 ;;
                *) echo "unknown argument: $1" >&2; exit 2 ;;
              esac
              shift 2
            done
            for v in out skey scrt rkey rcrt; do
              if [ -z "''${!v}" ]; then
                echo "usage: mk${app}-app --out DIR --sysext-key K --sysext-cert C --rauc-key K --rauc-cert C [--sysext-key-source SRC]" >&2
                exit 2
              fi
            done

            work=$(mktemp -d)
            trap 'rm -rf "$work"' EXIT
            # Writable copy for repart cleanup
            mkdir "$work/tree" "$work/bundle"
            cp -R --no-preserve=mode ${tree}/usr "$work/tree/"
            chmod 755 "$work"/tree/usr/bin/* "$work"/tree/usr/lib/syncro/gadget-functions

            mkdir -p "$out"
            rm -f "$out/app.raw" "$out/${app}.raucb"
            # -all-root sets root as owner, not invoking user
            SYSTEMD_REPART_MKFS_OPTIONS_SQUASHFS=-all-root TMPDIR=/tmp \
              ${pkgs.systemd}/bin/systemd-repart --offline=yes --empty=create \
              --size=auto --architecture=arm --definitions=${./packaging/repart.d} \
              --root="$work/tree" --private-key-source="$ssrc" \
              --private-key="$skey" --certificate="$scrt" "$out/app.raw"

            cp ${manifest} "$work/bundle/manifest.raucm"
            cp "$out/app.raw" "$work/bundle/app.raw"
            # Target kernel also mounts bundle, needs xz not gzip
            ${pkgs.rauc}/bin/rauc bundle --cert="$rcrt" --key="$rkey" \
              --mksquashfs-args="-comp xz" "$work/bundle" "$out/${app}.raucb"
          '';
        };

      pkgsHost = nixpkgs.legacyPackages.${system};
      sdkHost = dbl-buildroot.packages.${system}.toolchain;
      insecureKey = "${dbl-buildroot}/board/myc-yf135/insecure-test-key/insecure-test-key";
      # Bundle signed with dbl-buildroot public insecure test key, debug Syncro-OS only
      mkAppDebug = app:
        let mk = mkApp { pkgs = pkgsHost; sdk = sdkHost; inherit app; };
        in pkgsHost.writeShellApplication {
          name = "mk${app}-app-debug";
          text = ''
            exec ${mk}/bin/mk${app}-app "$@" \
              --sysext-key ${insecureKey}.key --sysext-cert ${insecureKey}.crt \
              --rauc-key ${insecureKey}.key --rauc-cert ${insecureKey}.crt
          '';
        };
      perApp = f: nixpkgs.lib.mapAttrs' f apps;

      # syncro-os rootfs overlays, without store references
      osOverlays = nixpkgs.lib.mapAttrs
        (app: _: mkOsOverlay { pkgs = pkgsHost; sdk = sdkHost; inherit app; }) apps;

      # Push overlays to cachix, write fetchClosure { fromPath; toPath; } JSON
      # toPath from cached NAR, local rewrite can differ
      # Usage
      #   publish-overlays --out FILE [--cache NAME] [--store-url URL]
      #     [--pin [--pin-suffix S] [--keep-revisions N]]
      publishOverlays = pkgsHost.writeShellApplication {
        name = "publish-overlays";
        # nix, cachix from host PATH
        runtimeInputs = [ pkgsHost.jq ];
        text = ''
          out="" cache=deadbandlabs url="" pin="" suffix="" keep=()
          while [ $# -gt 0 ]; do
            case $1 in
              --out) out=$2; shift ;;
              --cache) cache=$2; shift ;;
              --store-url) url=$2; shift ;;
              --pin) pin=1 ;;
              --pin-suffix) suffix=$2; shift ;;
              --keep-revisions) keep=(--keep-revisions "$2"); shift ;;
              *) echo "unknown argument: $1" >&2; exit 2 ;;
            esac
            shift
          done
          if [ -z "$out" ]; then
            echo "usage: publish-overlays --out FILE [--cache NAME] [--store-url URL] [--pin [--pin-suffix S] [--keep-revisions N]]" >&2
            exit 2
          fi
          url=''${url:-https://$cache.cachix.org}

          overlays=(${toString (nixpkgs.lib.mapAttrsToList (app: p: "${app}=${p}") osOverlays)})
          json=$(jq -n --arg rev ${appVersion} --arg sdk ${sdkHost} \
            '{rev: $rev, sdk: $sdk, overlays: {}}')
          for e in "''${overlays[@]}"; do
            app=''${e%%=*} path=''${e#*=}
            cachix push "$cache" "$path"
            # Build-time lookup cached a miss for $path
            ca=$(nix store make-content-addressed --json \
              --option narinfo-cache-negative-ttl 0 --from "$url" "$path" \
              | jq -er --arg p "$path" '.rewrites[$p]')
            if [ -n "$pin" ]; then
              cachix pin "$cache" "syncro-apps-overlay-$app$suffix" "$path" "''${keep[@]}"
            fi
            json=$(jq --arg app "$app" --arg from "$path" --arg to "$ca" \
              '.overlays[$app] = {fromPath: $from, toPath: $to}' <<<"$json")
          done
          printf '%s\n' "$json" > "$out"
          cat "$out"
        '';
      };
    in
    {
      # Used by syncro-os
      # * mkOsOverlay { pkgs; sdk; app = "cogbox"; } for rootfs overlay dir
      # * mkApp { pkgs; sdk; app; } for app sysext bundle builder
      lib.apps = builtins.attrNames apps;
      lib.mkWorkspace = mkWorkspace;
      lib.mkOsOverlay = mkOsOverlay;
      lib.mkApp = mkApp;

      packages.${system} =
        perApp (app: _: nixpkgs.lib.nameValuePair "app-${app}"
          (mkApp { pkgs = pkgsHost; sdk = sdkHost; inherit app; }))
        // perApp (app: _: nixpkgs.lib.nameValuePair "app-${app}-debug" (mkAppDebug app))
        // perApp (app: _: nixpkgs.lib.nameValuePair "overlay-${app}" osOverlays.${app})
        // {
          publish-overlays = publishOverlays;
          default = mkWorkspace { pkgs = pkgsHost; sdk = sdkHost; };
          # Usage
          #   nix run .#app-<name>-debug -- --out DIR
          # app / app-debug = cogbox
          app = self.packages.${system}.app-cogbox;
          app-debug = self.packages.${system}.app-cogbox-debug;
        };

      devShells.${system}.default =
        let
          pkgs = nixpkgs.legacyPackages.${system};
          sdk = dbl-buildroot.packages.${system}.toolchain;
          rustToolchain = rustToolchainFor system;
          tools = import ./devtools.nix { inherit pkgs; };
        in
        pkgs.mkShell {
          packages = [
            rustToolchain
            pkgs.rust-analyzer
          ] ++ builtins.attrValues tools;
          "${linkerEnv}" = "${sdk}/bin/arm-buildroot-linux-gnueabihf-gcc";
          shellHook = ''
            export CARGO_HOME="$PWD/.cargo-home"
            echo "syncro-apps (cross: ${target})"
          '';
        };
    };
}
