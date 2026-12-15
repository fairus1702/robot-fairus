# Robot Fairus

**PID-Based Robot Manipulator with Git & CI/CD Integration**

## 📖 Deskripsi Proyek

**Pengembangan Sistem Kendali Posisi Joint Robot Manipulator Berbasis PID dengan Integrasi Git dan CI/CD**

Proyek ini mengimplementasikan sistem kendali posisi joint robot manipulator 1-DOF berbasis PID yang dilengkapi dengan pembatas saturasi keluaran, proteksi *conditional integration anti-windup*, simulasi numerik, serta pengujian otomatis. Proyek ini juga menerapkan Git, Conventional Commits, Pull Request, dan integrasi CI/CD menggunakan GitHub Actions dalam pengembangan perangkat lunak robotika.

## Informasi Akademik

| Informasi | Keterangan |
| :--- | :--- |
| Nama | Fairus |
| NIM | 4222401043 |
| Jurusan | Teknik Elektro |
| Program Studi | Teknik Rekayasa Robotika |
| Mata Kuliah | RET502 - Arsitektur Sistem Robot Cerdas |
| Dosen | Ryan Satria Wijaya, S.Tr.T., M.Tr.T. |
| Praktikum | Week 8 - Version Control and CI/CD |
| Semester | Gasal 2026/2027 |

## Repository Structure

```text
robot-fairus/
├── .github/
│   └── workflows/
│       └── robot-ci.yml
├── docker/
├── docs/
│   └── images/
│       ├── pid_baseline_response.png
│       └── pid_comparison.png
├── firmware/
│   ├── __init__.py
│   └── pid_controller.py
├── hardware/
├── ros2_ws/
│   └── src/
├── simulation/
│   ├── __init__.py
│   ├── compare_response.py
│   ├── joint_simulation.py
│   └── plot_response.py
├── tests/
│   ├── __init__.py
│   ├── test_anti_windup.py
│   └── test_pid.py
├── .gitattributes
├── .gitignore
├── README.md
└── requirements.txt
