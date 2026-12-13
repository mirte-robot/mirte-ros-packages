# Config files

The MIRTE Master config files are updated from `mirte_bringup/config/control/...` on push to GitHub.
Only update them here if using this package directly.

If you're using `mirte_bringup` launch files, edit them over there:

- [mirte_master_base_hardware.yaml](../../../../mirte_bringup/config/control/mirte_master_base_hardware.yaml)
- [mirte_master_base_control.yaml](../../../../mirte_bringup/config/control/mirte_master_base_control.yaml)

The MIRTE Pioneer config files only live in this package:

- `mirte_pioneer_base_hardware.yaml`: hardware interface settings, including the motor name per wheel
  joint (edited by the web interface).
- `mirte_pioneer_base_control.yaml`: controller manager and diff drive controller.
