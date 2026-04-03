import pygame
import time


def main():
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("No controller detected.")
        return

    joystick = pygame.joystick.Joystick(0)
    joystick.init()

    print(f"Connected controller: {joystick.get_name()}")
    print(f"Buttons: {joystick.get_numbuttons()}")
    print(f"Axes: {joystick.get_numaxes()}")
    print(f"Hats: {joystick.get_numhats()}")
    print("Listening for input... Press Ctrl+C to quit.\n")

    try:
        while True:
            pygame.event.pump()

            for event in pygame.event.get():
                if event.type == pygame.JOYBUTTONDOWN:
                    print(f"Button {event.button} pressed")
                elif event.type == pygame.JOYBUTTONUP:
                    print(f"Button {event.button} released")

                elif event.type == pygame.JOYAXISMOTION:
                    # ignore tiny stick drift
                    if abs(event.value) > 0.1:
                        print(f"Axis {event.axis}: {event.value:.3f}")

                elif event.type == pygame.JOYHATMOTION:
                    print(f"Hat {event.hat}: {event.value}")

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\nExiting...")

    finally:
        joystick.quit()
        pygame.joystick.quit()
        pygame.quit()


if __name__ == "__main__":
    main()