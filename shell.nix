{ pkgs ? import <nixpkgs> {} }:

pkgs.mkShell {
  buildInputs = with pkgs; [
    icestorm
    iverilog
    yosys
    nextpnr
    python3Packages.apycula
  ];

  shellHook = ''
    export ICESTORM_INSTALL_PREFIX=${pkgs.icestorm}
  '';
}
