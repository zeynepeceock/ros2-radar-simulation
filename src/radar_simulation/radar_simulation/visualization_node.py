#!/usr/bin/env python3
"""Visualization node: PPI radar display, world view, and info panel."""

import math
from collections import deque

import pygame
import rclpy
from rclpy.node import Node
from radar_simulation_msgs.msg import TargetList, Detection, Track


# Colors (radar green theme)
COLOR_BG = (8, 18, 12)
COLOR_PANEL = (14, 28, 20)
COLOR_RADAR_RING = (0, 70, 35)
COLOR_RADAR_GRID = (0, 45, 22)
COLOR_SWEEP = (0, 255, 80)
COLOR_SWEEP_FADE = (0, 120, 50)
COLOR_BLIP = (255, 255, 100)
COLOR_BLIP_GLOW = (255, 255, 180)
COLOR_TRUTH = (100, 200, 255)
COLOR_MEAS = (255, 90, 90)
COLOR_TRACK = (255, 180, 50)
COLOR_TRAIL = (60, 120, 80)
COLOR_TEXT = (180, 255, 200)
COLOR_TEXT_DIM = (100, 160, 120)
COLOR_RADAR_BASE = (80, 90, 85)
COLOR_DISH = (200, 210, 200)
COLOR_SCANNER = (80, 220, 120)
COLOR_LABEL = (140, 200, 160)


class VisualizationNode(Node):
    """Pygame-based radar PPI and simulation visualization."""

    def __init__(self):
        super().__init__('visualization_node')

        self.declare_parameter('max_range', 80.0)
        self.declare_parameter('trail_length', 200)
        self.declare_parameter('window_width', 1280)
        self.declare_parameter('window_height', 720)

        self.max_range = self.get_parameter('max_range').value
        self.trail_len = self.get_parameter('trail_length').value
        w = self.get_parameter('window_width').value
        h = self.get_parameter('window_height').value

        self.targets = None
        self.detection = None
        self.track = None
        self.trails = {}
        self.meas_trail = deque(maxlen=self.trail_len)
        self.track_trail = deque(maxlen=self.trail_len)
        self.ppi_blips = deque(maxlen=40)

        self.targets_sub = self.create_subscription(
            TargetList, '/truth', self.targets_cb, 10
        )
        self.det_sub = self.create_subscription(
            Detection, '/detections', self.det_cb, 10
        )
        self.track_sub = self.create_subscription(
            Track, '/track', self.track_cb, 10
        )

        pygame.init()
        pygame.display.set_caption('ROS2 Radar Simülasyonu — Hedef Tespiti ve Takibi')
        self.screen = pygame.display.set_mode((w, h))
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont('consolas', 16)
        self.font_lg = pygame.font.SysFont('consolas', 20, bold=True)
        self.font_sm = pygame.font.SysFont('consolas', 13)
        self.running = True

        self.ppi_rect = pygame.Rect(10, 10, 520, 520)
        self.world_rect = pygame.Rect(540, 10, 520, 520)
        self.panel_rect = pygame.Rect(1070, 10, 200, 700)

        self.get_logger().info('Visualization node started — pygame window open.')

    def _scanner(self):
        if not self.targets:
            return None
        for t in self.targets.targets:
            if t.is_scanner:
                return t
        return None

    def targets_cb(self, msg: TargetList):
        self.targets = msg
        for t in msg.targets:
            if t.id not in self.trails:
                self.trails[t.id] = deque(maxlen=self.trail_len)
            self.trails[t.id].append((t.x, t.y))

    def det_cb(self, msg: Detection):
        self.detection = msg
        if msg.detected:
            self.meas_trail.append((msg.measured_x, msg.measured_y))
            self.ppi_blips.append(
                (msg.range, msg.bearing, self.get_clock().now().nanoseconds)
            )

    def track_cb(self, msg: Track):
        self.track = msg
        if msg.initialized:
            self.track_trail.append((msg.x, msg.y))

    def _polar_to_ppi(self, cx, cy, radius_px, range_m, bearing_rad):
        r_frac = min(range_m / self.max_range, 1.0)
        dist = r_frac * radius_px
        px = cx + dist * math.sin(bearing_rad)
        py = cy - dist * math.cos(bearing_rad)
        return int(px), int(py)

    def _world_to_screen(self, wx, wy, rect, scale):
        cx = rect.centerx
        cy = rect.centery
        sx = cx + wx * scale
        sy = cy - wy * scale
        return int(sx), int(sy)

    def _draw_route_ellipse(self, rect, scale):
        cx, cy = self._world_to_screen(0, 0, rect, scale)
        rx = int(self.route_rx * scale)
        ry = int(self.route_ry * scale)
        if rx > 0 and ry > 0:
            pygame.draw.ellipse(
                self.screen, (40, 80, 55),
                (cx - rx, cy - ry, 2 * rx, 2 * ry), 2,
            )

    def _draw_radar_beam(self, rx, ry, azimuth, beam_len):
        sweep_ex = rx + beam_len * math.sin(azimuth)
        sweep_ey = ry - beam_len * math.cos(azimuth)
        for w, col in [(12, (0, 60, 30)), (6, (0, 140, 55)), (2, COLOR_SWEEP)]:
            pygame.draw.line(self.screen, col, (rx, ry), (sweep_ex, sweep_ey), w)
        for fade in range(1, 8):
            fa = azimuth - math.radians(fade * 4)
            fx = rx + beam_len * math.sin(fa)
            fy = ry - beam_len * math.cos(fa)
            pygame.draw.line(
                self.screen, (0, max(40, 120 - fade * 12), 30),
                (rx, ry), (fx, fy), 1,
            )

    def _draw_mobile_robot(self, sx, sy, heading, color, label=None, size=1.0):
        hl = int(22 * size)
        hw = int(14 * size)
        cos_h = math.cos(heading)
        sin_h = math.sin(heading)

        def rot(dx, dy):
            return (
                sx + int(dx * cos_h - dy * sin_h),
                sy - int(dx * sin_h + dy * cos_h),
            )

        nose = rot(hl, 0)
        back_l = rot(-hl * 0.5, hw)
        back_r = rot(-hl * 0.5, -hw)
        body = [nose, back_l, back_r]
        pygame.draw.polygon(self.screen, color, body)
        pygame.draw.polygon(self.screen, (255, 255, 255), body, 1)
        if label:
            lbl = self.font_sm.render(label, True, (200, 200, 200))
            self.screen.blit(lbl, (sx - 40, sy + int(18 * size)))

    def _draw_aerial_drone(self, sx, sy, altitude, name):
        offset = int(min(altitude * 0.8, 25))
        dy = sy - offset
        pygame.draw.line(self.screen, (100, 100, 120), (sx, sy), (sx, dy), 1)
        pts = [(sx, dy - 10), (sx - 12, dy + 6), (sx + 12, dy + 6)]
        pygame.draw.polygon(self.screen, (80, 160, 255), pts)
        pygame.draw.polygon(self.screen, (200, 230, 255), pts, 1)
        pygame.draw.line(self.screen, (150, 150, 160), (sx - 14, dy + 2), (sx + 14, dy + 2), 2)
        pygame.draw.line(self.screen, (150, 150, 160), (sx, dy - 8), (sx, dy + 8), 2)
        lbl = self.font_sm.render(f'{name} ({altitude:.0f}m)', True, (120, 180, 255))
        self.screen.blit(lbl, (sx - 50, dy - 28))

    def draw_ppi(self):
        rect = self.ppi_rect
        cx, cy = rect.centerx, rect.centery
        radius = min(rect.width, rect.height) // 2 - 20

        pygame.draw.rect(self.screen, COLOR_PANEL, rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_RADAR_RING, rect, 2, border_radius=8)

        title = self.font_lg.render('RADAR PPI', True, COLOR_TEXT)
        self.screen.blit(title, (rect.x + 15, rect.y + 8))

        pygame.draw.circle(self.screen, COLOR_BG, (cx, cy), radius)
        pygame.draw.circle(self.screen, COLOR_RADAR_RING, (cx, cy), radius, 2)

        for ring_range in [20, 40, 60, 80]:
            if ring_range > self.max_range:
                continue
            r_px = int(radius * ring_range / self.max_range)
            pygame.draw.circle(self.screen, COLOR_RADAR_GRID, (cx, cy), r_px, 1)
            lbl = self.font_sm.render(f'{ring_range}m', True, COLOR_TEXT_DIM)
            self.screen.blit(lbl, (cx + 4, cy - r_px - 14))

        for angle_deg in range(0, 360, 30):
            angle = math.radians(angle_deg)
            ex = cx + radius * math.sin(angle)
            ey = cy - radius * math.cos(angle)
            pygame.draw.line(self.screen, COLOR_RADAR_GRID, (cx, cy), (ex, ey), 1)

        azimuth = self.detection.radar_azimuth if self.detection else 0.0
        for i in range(30, 0, -2):
            fade_angle = azimuth - math.radians(i * 0.8)
            ex = cx + radius * math.sin(fade_angle)
            ey = cy - radius * math.cos(fade_angle)
            alpha = max(20, 180 - i * 5)
            color = (0, alpha, int(alpha * 0.4))
            pygame.draw.line(self.screen, color, (cx, cy), (ex, ey), 2)

        sweep_ex = cx + radius * math.sin(azimuth)
        sweep_ey = cy - radius * math.cos(azimuth)
        pygame.draw.line(self.screen, COLOR_SWEEP, (cx, cy), (sweep_ex, sweep_ey), 3)
        pygame.draw.circle(self.screen, COLOR_SWEEP, (cx, cy), 4)

        now_ns = self.get_clock().now().nanoseconds
        for rng, brg, t_ns in self.ppi_blips:
            age = (now_ns - t_ns) * 1e-9
            if age > 3.0:
                continue
            bx, by = self._polar_to_ppi(cx, cy, radius, rng, brg)
            glow = max(80, 255 - int(age * 60))
            pygame.draw.circle(
                self.screen, (glow, glow, glow // 2), (bx, by), 10
            )
            pygame.draw.circle(self.screen, COLOR_BLIP_GLOW, (bx, by), 6)
            pygame.draw.circle(self.screen, COLOR_BLIP, (bx, by), 3)

        if self.targets:
            scanner = self._scanner()
            sx = scanner.x if scanner else 0.0
            sy = scanner.y if scanner else 0.0
            for t in self.targets.targets:
                if t.is_scanner:
                    continue
                dx = t.x - sx
                dy = t.y - sy
                tr = math.hypot(dx, dy)
                tb = math.atan2(dx, dy)
                if tr <= self.max_range:
                    tx, ty = self._polar_to_ppi(cx, cy, radius, tr, tb)
                    col = (80, 160, 255) if t.is_aerial else (255, 80, 60)
                    pygame.draw.circle(self.screen, col, (tx, ty), 7)
                    if t.is_aerial:
                        pygame.draw.circle(self.screen, (200, 230, 255), (tx, ty), 3)

        if self.track and self.track.initialized and self.detection:
            dx = self.track.x - self.detection.scanner_x
            dy = self.track.y - self.detection.scanner_y
            t_rng = math.hypot(dx, dy)
            t_brg = math.atan2(dx, dy)
            if t_rng <= self.max_range:
                tkx, tky = self._polar_to_ppi(cx, cy, radius, t_rng, t_brg)
                pygame.draw.circle(self.screen, COLOR_TRACK, (tkx, tky), 5)

        legend_y = rect.bottom - 90
        for color, label in [
            (COLOR_SCANNER, 'Scanner robot'),
            (COLOR_MEAS, 'Hareketli radar'),
            (COLOR_BLIP, 'Algilama'),
            (COLOR_TRACK, 'Tahmin'),
            (COLOR_SWEEP, 'Radar isini'),
        ]:
            pygame.draw.circle(self.screen, color, (rect.x + 20, legend_y), 5)
            self.screen.blit(
                self.font_sm.render(label, True, COLOR_TEXT_DIM),
                (rect.x + 32, legend_y - 7),
            )
            legend_y += 18

    def draw_world(self):
        rect = self.world_rect
        pygame.draw.rect(self.screen, COLOR_PANEL, rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_RADAR_RING, rect, 2, border_radius=8)

        title = self.font_lg.render('SIMULASYON ORTAMI', True, COLOR_TEXT)
        self.screen.blit(title, (rect.x + 15, rect.y + 8))

        scale = min(rect.width, rect.height) * 0.42 / self.max_range

        for g in range(-80, 81, 20):
            x1, y0 = self._world_to_screen(g, -80, rect, scale)
            x2, y1 = self._world_to_screen(g, 80, rect, scale)
            pygame.draw.line(self.screen, (20, 40, 28), (x1, y0), (x2, y1), 1)
            x0, y1 = self._world_to_screen(-80, g, rect, scale)
            x1, y2 = self._world_to_screen(80, g, rect, scale)
            pygame.draw.line(self.screen, (20, 40, 28), (x0, y1), (x1, y2), 1)

        if self.targets:
            for tid, trail in self.trails.items():
                if len(trail) > 1:
                    col = COLOR_SCANNER if tid == 0 else COLOR_TRAIL
                    pts = [self._world_to_screen(x, y, rect, scale) for x, y in trail]
                    pygame.draw.lines(self.screen, col, False, pts, 2 if tid == 0 else 1)

            scanner = self._scanner()
            if scanner and self.detection:
                sx, sy = self._world_to_screen(scanner.x, scanner.y, rect, scale)
                self._draw_mobile_robot(
                    sx, sy, scanner.heading, COLOR_SCANNER,
                    'Scanner Robot (radar)', 1.1,
                )
                beam_len = int(scale * 35)
                self._draw_radar_beam(sx, sy, self.detection.radar_azimuth, beam_len)
                pygame.draw.line(
                    self.screen, COLOR_DISH,
                    (sx, sy - 12), (sx, sy - 28), 3,
                )
                pygame.draw.rect(
                    self.screen, COLOR_DISH,
                    (sx - 10, sy - 32, 20, 6), border_radius=2,
                )

            for t in self.targets.targets:
                if t.is_scanner:
                    continue
                px, py = self._world_to_screen(t.x, t.y, rect, scale)
                if t.is_aerial:
                    self._draw_aerial_drone(px, py, t.z, t.name)
                else:
                    self._draw_mobile_robot(
                        px, py, t.heading, (220, 60, 50),
                        f'Radar {t.id}', 0.9,
                    )

        if self.meas_trail:
            for mx, my in list(self.meas_trail)[-15:]:
                px, py = self._world_to_screen(mx, my, rect, scale)
                pygame.draw.circle(self.screen, COLOR_BLIP, (px, py), 5)

        if self.track and self.track.initialized:
            tkx, tky = self._world_to_screen(self.track.x, self.track.y, rect, scale)
            pygame.draw.circle(self.screen, COLOR_TRACK, (tkx, tky), 8, 2)

    def draw_panel(self):
        rect = self.panel_rect
        pygame.draw.rect(self.screen, COLOR_PANEL, rect, border_radius=8)
        pygame.draw.rect(self.screen, COLOR_RADAR_RING, rect, 2, border_radius=8)

        title = self.font_lg.render('BILGI', True, COLOR_TEXT)
        self.screen.blit(title, (rect.x + 15, rect.y + 12))

        y = rect.y + 50
        line_h = 28

        def row(label, value, highlight=False):
            nonlocal y
            col = COLOR_TEXT if highlight else COLOR_TEXT_DIM
            self.screen.blit(self.font_sm.render(label, True, col), (rect.x + 12, y))
            self.screen.blit(
                self.font.render(str(value), True, COLOR_TEXT),
                (rect.x + 12, y + 14),
            )
            y += line_h + 10

        scanner = self._scanner()
        if scanner:
            row('Scanner X', f'{scanner.x:.2f} m')
            row('Scanner Y', f'{scanner.y:.2f} m')
            row('Scanner Hizi', f'{scanner.speed:.2f} m/s')
        else:
            row('Scanner X', '—')
            row('Scanner Y', '—')
            row('Scanner Hizi', '—')

        y += 5
        pygame.draw.line(
            self.screen, COLOR_RADAR_GRID,
            (rect.x + 10, y), (rect.right - 10, y), 1
        )
        y += 15

        if self.detection:
            az_deg = math.degrees(self.detection.radar_azimuth) % 360
            row('Radar Durumu', f'Tarama {az_deg:.0f}°')
        else:
            row('Radar Durumu', 'Baslatiliyor...')

        if self.detection and self.detection.detected:
            row('Algilama', 'TESPIT EDILDI', highlight=True)
            row('Hedef', self.detection.target_name)
            tip = 'HAVA' if self.detection.target_is_aerial else 'YER'
            row('Tip', tip)
            row('Mesaafe', f'{self.detection.range:.2f} m')
            row('Aci', f'{math.degrees(self.detection.bearing):.1f}°')
            if self.detection.target_is_aerial:
                row('Yukseklik', f'{self.detection.altitude:.1f} m')
        else:
            row('Algilama', 'Tarama devam ediyor')

        if self.track and self.track.initialized:
            y += 5
            pygame.draw.line(
                self.screen, COLOR_RADAR_GRID,
                (rect.x + 10, y), (rect.right - 10, y), 1
            )
            y += 15
            row('Tahmin X', f'{self.track.x:.2f} m')
            row('Tahmin Y', f'{self.track.y:.2f} m')
            t_speed = math.hypot(self.track.vx, self.track.vy)
            row('Tahmin Hizi', f'{t_speed:.2f} m/s')

        topics_y = rect.bottom - 90
        self.screen.blit(
            self.font_sm.render('ROS2 Topics:', True, COLOR_LABEL),
            (rect.x + 12, topics_y),
        )
        for i, topic in enumerate(['/truth', '/detections', '/track']):
            self.screen.blit(
                self.font_sm.render(topic, True, COLOR_TEXT_DIM),
                (rect.x + 12, topics_y + 18 + i * 16),
            )

    def run_loop(self):
        while self.running and rclpy.ok():
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    self.running = False

            rclpy.spin_once(self, timeout_sec=0.0)

            self.screen.fill(COLOR_BG)
            self.draw_ppi()
            self.draw_world()
            self.draw_panel()

            hint = self.font_sm.render(
                'ESC: Cikis  |  target_node  radar_node  tracking_node  visualization_node',
                True, COLOR_TEXT_DIM,
            )
            self.screen.blit(hint, (10, 700))
            pygame.display.flip()
            self.clock.tick(30)

        pygame.quit()


def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()
    try:
        node.run_loop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
