{ pkgs ? import <nixpkgs> {} }:

pkgs.mkShell {
  buildInputs = with pkgs; [
    icestorm
    yosys
    nextpnr
    python3Packages.apycula
  ];

  shellHook = ''
    export ICESTORM_INSTALL_PREFIX=${pkgs.icestorm}
  '';
}
