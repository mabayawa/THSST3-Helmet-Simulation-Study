# hud.py
import pygame
import math

class HUD:
    def __init__(self, width, height):
        self.width = width
        self.height = height
        pygame.font.init()

        self.font_big = pygame.font.SysFont("Arial", 36, bold=True)
        self.font_small = pygame.font.SysFont("Arial", 24)

        self.direction_text = "FOLLOW THE ROAD"
        self.scenario_text = ""
        self.speed_kmh = 0.0

    def update(self, vehicle):
        v = vehicle.get_velocity()
        self.speed_kmh = 3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)

    def set_direction(self, text):
        self.direction_text = text

    def set_scenario(self, text):
        self.scenario_text = text

    def draw(self, surface):
        # Semi-transparent HUD background
        hud_surface = pygame.Surface((self.width, self.height), pygame.SRCALPHA)
        hud_surface.fill((0, 0, 0, 0))

        # Speedometer
        speed_text = self.font_big.render(
            f"{int(self.speed_kmh)} km/h", True, (255, 255, 255)
        )
        hud_surface.blit(speed_text, (30, self.height - 80))

        # Direction guidance (top center)
        direction_render = self.font_big.render(
            self.direction_text, True, (0, 255, 255)
        )
        rect = direction_render.get_rect(center=(self.width // 2, 40))
        hud_surface.blit(direction_render, rect)

        # Scenario cue (below direction)
        if self.scenario_text:
            scenario_render = self.font_small.render(
                self.scenario_text, True, (255, 200, 0)
            )
            srect = scenario_render.get_rect(center=(self.width // 2, 80))
            hud_surface.blit(scenario_render, srect)

        surface.blit(hud_surface, (0, 0))
