{
  description = "Meta-packages for MCL Legged Robot Control";

  inputs = {
    nixpkgs_2411.url = "github:nixos/nixpkgs/nixos-24.11";
    nixpkgs_2511.url = "github:nixos/nixpkgs/nixos-25.11";
    nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
    nixpkgs.follows = "nix-ros-overlay/nixpkgs";  # ! IMPORTANT 
    nixgl.url = "github:nix-community/nixGL";
  };

  outputs = { self, nixpkgs, nixpkgs_2411, nixpkgs_2511, nix-ros-overlay, nixgl }:
    let
      system = "x86_64-linux";
      
      pkgs = import nixpkgs_2511 {
        inherit system;
        # unfree (nvidia-x11-*-nixGL) 허용
        config = {
          allowUnfree = true;
        };
        # config.allowUnfree = true;
        overlays = [
          nixgl.overlay
          (final: prev: {
            soem = prev.soem.overrideAttrs (old: {
              cmakeFlags = (old.cmakeFlags or []) ++ [
                "-DCMAKE_POLICY_VERSION_MINIMUM=3.5"
              ];
            });
          })
        ];
      };

      rospkgs_base = import nixpkgs {
        inherit system;
        config = {
          allowUnfree = true;
        };
        overlays = [
          nix-ros-overlay.overlays.default
          nixgl.overlay
          (final: prev: {
            soem = prev.soem.overrideAttrs (old: {
              cmakeFlags = (old.cmakeFlags or []) ++ [
                "-DCMAKE_POLICY_VERSION_MINIMUM=3.5"
              ];
            });
          })
        ];
      };

      rospkgs = rospkgs_base.rosPackages.humble;
      rosPackages = with rospkgs; [
        rclcpp
        ros-core
        ament-cmake-core
        
        std-msgs
        sensor-msgs
        geometry-msgs

        joy
        rosbag2
      ];

      mylib = pkgs.callPackage ./mylib {};
      mcl-quadruped-msgs = rospkgs.callPackage ./msgs {};
      mcl-quadruped-gui = rospkgs.callPackage ./gui {
        inherit mylib mcl-quadruped-msgs;
      };

      projectPackages = [
        mylib
        mcl-quadruped-msgs
      ];
      
      guiPackages = [
        mcl-quadruped-gui
        pkgs.nixgl.auto.nixGLDefault
      ];
      


    in
      {
        devShells.${system} = {
          default = pkgs.mkShell {
            packages = [
              mylib
              pkgs.colcon
              pkgs.libbpf
              pkgs.osqp

              (rospkgs.buildEnv {
                paths = rosPackages
                        ++ projectPackages
                        ++ [];
              })
            ];
          };

          gui = pkgs.mkShell {
            shellHook = ''
              alias start_gui="nixGL ros2 run mcl_quadruped_gui mcl_quadruped_gui --force-discover"
              alias designer='QT_QPA_PLATFORM=xcb nixGL designer'
              export PS1="(gui) $PS1"
            '';

            packages = [
              pkgs.qt5.qttools
              pkgs.nixgl.auto.nixGLDefault

              (rospkgs.buildEnv {
                paths = rosPackages 
                        ++ guiPackages;
              })
            ];
          };

          sim = pkgs.mkShell {
            shellHook = ''
              alias start_sim="nixGL ./main"
              export PS1="(sim) $PS1"
              export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$HOME/libtorch/lib"
            '';

            packages = [
              pkgs.mujoco 
              pkgs.glfw
              pkgs.nixgl.auto.nixGLDefault    # 여기 중요
              pkgs.mesa-demos                 # glxinfo 테스트용

              pkgs.pinocchio
              pkgs.crocoddyl
              pkgs.osqp
              pkgs.lapack
              pkgs.openblas
              pkgs.mumps
              pkgs.suitesparse
              
              (rospkgs.buildEnv {
                paths = rosPackages;
              })
            ];
          };
        };
      };

  nixConfig = {
    bash-prompt-prefix = "\\[\\e[38;5;12m\\](nix)\\[\\e[38;5;220m\\] ";

    extra-substituters = [
      "https://ros.cachix.org"
      "https://nix-community.cachix.org"
    ];
    
    extra-trusted-public-keys = [
      "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo="
      "nix-community.cachix.org-1:mB9FSh9qf2dCimDSUo8Zy7bkq5CX+/rkCWyvRCYg3Fs="
    ];
  };
}
