# hud.py
import pygame
import math


class HUD:
    def __init__(self, width, height):
        self.width = width
        self.height = height
        pygame.font.init()

        self.scale = height / 720

        self.font_big = pygame.font.SysFont("Arial", int(36 * self.scale), bold=True)
        self.font_small = pygame.font.SysFont("Arial", int(24 * self.scale))
        self.font_indicator = pygame.font.SysFont("Arial", int(20 * self.scale))

        self.direction_text = "FOLLOW THE ROAD"
        self.scenario_text = ""
        self.speed_kmh = 0.0

        self.vehicle_control = None
        self.speed_limit = None
        self.arrow_angle = None

        self.margin = int(40 * self.scale)

    def update(self, vehicle, control=None):
        """Update speed and latest control inputs."""
        v = vehicle.get_velocity()
        self.speed_kmh = 3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)
        if control is not None:
            self.vehicle_control = control

    def set_direction(self, text):
        self.direction_text = text

    def set_scenario(self, text):
        self.scenario_text = text

    def set_arrow(self, angle_rad):
        self.arrow_angle = angle_rad

    def set_speed_limit(self, speed):
        self.speed_limit = speed

    def draw_arrow(self, surface):
        if self.arrow_angle is None:
            return

        cx, cy = self.width // 2, self.height - 100
        length = 60

        end_x = cx + length * math.cos(self.arrow_angle)
        end_y = cy - length * math.sin(self.arrow_angle)

        pygame.draw.line(surface, (255, 255, 0), (cx, cy), (end_x, end_y), 6)
        pygame.draw.circle(surface, (255, 0, 0), (cx, cy), 6)

    def draw(self, surface):
        # Semi-transparent HUD background
        hud_surface = pygame.Surface((self.width, self.height), pygame.SRCALPHA)
        hud_surface.fill((0, 0, 0, 0))

        # Speedometer
        speed_text = self.font_big.render(
            f"{int(self.speed_kmh)} km/h", True, (255, 255, 255)
        )
        hud_surface.blit(
            speed_text,
            (self.margin, self.height - speed_text.get_height() - self.margin),
        )

        # Direction guidance (top center)
        direction_render = self.font_big.render(
            self.direction_text, True, (0, 255, 255)
        )
        rect = direction_render.get_rect(
            center=(self.width // 2, self.margin + direction_render.get_height() // 2)
        )
        hud_surface.blit(direction_render, rect)

        # Scenario cue (below direction)
        if self.scenario_text:
            scenario_render = self.font_small.render(
                self.scenario_text, True, (255, 200, 0)
            )
            srect = scenario_render.get_rect(
                center=(
                    self.width // 2,
                    rect.bottom + scenario_render.get_height(),
                )
            )
            hud_surface.blit(scenario_render, srect)
        # ----------------------------
        # SPEED LIMIT (RIGHT SIDE)
        # ----------------------------
        if self.speed_limit is not None:
            limit_color = (
                (255, 0, 0) if self.speed_kmh > self.speed_limit else (0, 255, 0)
            )
            limit_text = self.font_big.render(
                f"{int(self.speed_limit)}", True, limit_color
            )

            radius = int(self.height * 0.045)
            circle_center = (
                self.width - self.margin - radius,
                self.height - self.margin - radius,
            )
            pygame.draw.circle(hud_surface, (255, 255, 255), circle_center, radius, 3)
            text_rect = limit_text.get_rect(center=circle_center)
            hud_surface.blit(limit_text, text_rect)

        # ----------------------------
        # Control indicators: throttle, brake, reverse, handbrake
        # ----------------------------
        if self.vehicle_control:
            indicators = [
                (f"THROTTLE: {int(self.vehicle_control.throttle*100)}%", (0, 255, 0)),
                (f"BRAKE: {int(self.vehicle_control.brake*100)}%", (255, 0, 0)),
                (
                    f"REVERSE: {'ON' if self.vehicle_control.reverse else 'OFF'}",
                    (255, 255, 0),
                ),
                (
                    f"HANDBRAKE: {'ON' if self.vehicle_control.hand_brake else 'OFF'}",
                    (255, 0, 255),
                ),
            ]

            y = self.margin * 2
            for text, color in indicators:
                render = self.font_indicator.render(text, True, color)
                hud_surface.blit(render, (self.margin, y))
                y += render.get_height() + 6
        self.draw_arrow(hud_surface)

        surface.blit(hud_surface, (0, 0))
