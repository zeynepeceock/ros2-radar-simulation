# ROS2 Radar Simülasyonu: Hareketli Hedef Tespiti ve Takibi

Akademik ROS2 radar simülasyonu. Sabit radar istasyonu, elips rota üzerinde hareket eden mobil robot, dönen radar çanağı, hedef algılama ve Alpha-Beta takip.

## PDF’teki fikir

| Bileşen | Açıklama |
|---------|----------|
| Simülasyon ortamı | **Gazebo** — zemin, radar kulesi, hareketli robot |
| Hareketli hedef | Mavi mobil robot, elips rotada durmadan hareket eder |
| Radar istasyonu | Sabit kule + dönen çanak + yeşil radar ışını |
| Algılama | Işın hedefe gelince `/detections` yayınlanır |
| Takip | Alpha-Beta filtresi → `/track` |
| Görselleştirme | Pygame PPI radar ekranı + bilgi paneli |

## Mimari

```
target_node ──/truth──► radar_node ──/detections──► tracking_node ──/track──►
     │                        │                           │
     └──────────── gazebo_sim_node (Gazebo'da robot + çanak) ─┘
                              │
                    visualization_node (PPI radar arayüzü)
```

## Kurulum (WSL2 + ROS2 Humble)

```bash
cp -r "/mnt/c/Users/eceze/Desktop/robot_simülasyon" ~/robot_simulation
cd ~/robot_simulation
rm -rf robot_simülasyon build install log   # ic ice kopya varsa sil
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pip install --user pygame numpy   # gerekirse
```

## Çalıştırma — Gazebo (önerilen)

```bash
export DISPLAY=:0
source /opt/ros/humble/setup.bash
source ~/robot_simulation/install/setup.bash
ros2 launch radar_simulation simulation_gazebo.launch.py
```

Açılan pencereler:
1. **Gazebo** — robot hareket eder, radar çanağı döner, yeşil ışın görünür
2. **Pygame** — PPI radar ekranı ve bilgi paneli

## Çalıştırma — Sadece Pygame (Gazebo olmadan)

```bash
ros2 launch radar_simulation simulation.launch.py
```

## Topic’ler

| Topic | Mesaj | İçerik |
|-------|-------|--------|
| `/truth` | Truth | Gerçek hedef konumu |
| `/detections` | Detection | Range, bearing, algılama |
| `/track` | Track | Filtrelenmiş tahmin |

## Parametreler

`src/radar_simulation/config/params.yaml`

## Notlar

- Projeyi `~/robot_simulation` yolundan derleyin (`ü` karakteri WSL derlemesini bozar)
- Desktop’taki kodu güncelledikten sonra:  
  `cp -r "/mnt/c/Users/eceze/Desktop/robot_simülasyon/src/"* ~/robot_simulation/src/`
- Gazebo açılmazsa: `export DISPLAY=:0`

## Lisans

MIT
