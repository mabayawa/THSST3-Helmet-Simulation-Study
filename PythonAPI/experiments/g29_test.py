import pygame

pygame.init()
pygame.joystick.init()

# Detect all joysticks
for i in range(pygame.joystick.get_count()):
    joy = pygame.joystick.Joystick(i)
    joy.init()
    print(f"{i}: {joy.get_name()}")
# Read buttons
pygame.event.pump()
buttons = [joy.get_button(i) for i in range(joy.get_numbuttons())]
print("G-Shifter buttons:", buttons)
