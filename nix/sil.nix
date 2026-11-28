# The SIL VCU (sil/sil_main.cpp): the firmware's control logic as a Linux
# program on SocketCAN, for other repos' tests (ksu_daq's VM test runs the
# Pi's controller against it). The same sources and flags as `pio run -e
# sil`, built with plain gcc so it builds in the Nix sandbox:
#
#   nix build .#sil && ./result/bin/vcu-sil --healthy-ts
#   nix build .#sil-4wd_dti
#
# Its OTA key is the dev key (keys/ota-dev.pub), as `pio run -e sil` has it.
{ lib, stdenv, fetchzip, vehicle ? "rwd_emrax" }:

let
  # The vehicle's define, and the hash of its can_lib in platformio.ini's
  # ksu-ms-dbc release. A new release: update both platformio.ini and these
  # hashes (nix-prefetch-url --unpack <url>)
  vehicles = {
    rwd_emrax = {
      define = "VEHICLE_RWD_EMRAX";
      sha256 = "0j8v2zr8s3ws27lyx51d4k73n32hyrx2y848kvf6ifwb6w7llphr";
    };
    "4wd_dti" = {
      define = "VEHICLE_4WD_DTI";
      sha256 = "0n8l5r78pz657jypi211izwybah6c0p25j2lw25668rhqdz7kn8j";
    };
  };
  v = vehicles.${vehicle};

  # The one place the release is named
  release = builtins.head (builtins.match
    ".*\nrelease = ([^\n]*)\n.*"
    (builtins.readFile ../platformio.ini));

  can_lib = fetchzip {
    url = "${release}/can_lib_${vehicle}.tar.gz";
    inherit (v) sha256;
  };

  # The libraries in lib/, with what PlatformIO leaves out of the native
  # build: ksu-fw-common's Arduino-only sources (scripts/native_skip_arduino.py)
  libs = [ "ksu-fw-common" "monocypher" "ota" "vcu_boot" "vcu_control" "vcu_sim" ];
in
stdenv.mkDerivation {
  pname = "vcu-sil-${vehicle}";
  version = "0";

  src = lib.fileset.toSource {
    root = ./..;
    fileset = lib.fileset.unions [ ../include ../src ../sil ../lib ../keys/ota-dev.pub ];
  };

  buildPhase = ''
    runHook preBuild

    # scripts/ota_key.py: the public key as a list of bytes
    key=$(tr -d ' \n' < keys/ota-dev.pub | sed 's/../0x&,/g; s/,$//')

    flags=(
      -Wall -Werror=return-type
      -fsanitize=address,undefined,float-cast-overflow
      -fno-sanitize-recover=all -fno-omit-frame-pointer
      -DAUTO_VERSION=0 -DFW_PROJECT_IS_DIRTY=0 -DFW_PROJECT_IS_MAIN_OR_MASTER=0
      -D${v.define} -DVCU_OTA_PUBLIC_KEY=$key
      -Iinclude -Isrc -I${can_lib}
      ${lib.concatMapStringsSep " " (l: "-Ilib/${l}") libs}
    )

    sources=(src/*.cpp sil/sil_main.cpp ${can_lib}/car.c)
    for l in ${lib.concatStringsSep " " libs}; do
      sources+=(lib/$l/*.c lib/$l/*.cpp)
    done

    # A Makefile, so the compiles run in parallel and any failure stops it
    objects=()
    {
      for s in "''${sources[@]}"; do
        [ -e "$s" ] || continue
        case "$s" in
          src/main.cpp | */logger.cpp | */gps.cpp) continue ;;
        esac
        o=obj/$(echo "$s" | tr / _).o
        objects+=("$o")
        echo "$o: $s"
        if [[ $s == *.c ]]; then
          printf '\t@mkdir -p obj && $(CC) -c %s $< -o $@\n' "''${flags[*]}"
        else
          printf '\t@mkdir -p obj && $(CXX) -c -std=gnu++17 %s $< -o $@\n' "''${flags[*]}"
        fi
      done
      echo "vcu-sil: ''${objects[*]}"
      printf '\t$(CXX) -fsanitize=address,undefined,float-cast-overflow $^ -o $@\n'
    } > Makefile
    make -j"''${NIX_BUILD_CORES:-1}" vcu-sil

    runHook postBuild
  '';

  installPhase = ''
    install -Dm755 vcu-sil $out/bin/vcu-sil
  '';

  meta = {
    description = "The KSU VCU's control logic on SocketCAN (${vehicle})";
    mainProgram = "vcu-sil";
    platforms = lib.platforms.linux;
  };
}
