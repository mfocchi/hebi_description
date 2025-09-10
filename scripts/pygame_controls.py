import pygame
import threading
import rospy as ros
import numpy as np

RETURN_SPEED = 0.5
STEP_SPEED = 1.0
CLIP_SPEED = (-3, 3)

RETURN_ROTATION = 0.1
STEP_ROTATION = 0.1
CLIP_ROTATION = (-2, 2)

STEP_KP = 0.1  # Step size for K_p adjustment
STEP_KD = 0.01  # Step size for K_d adjustment

STEP_h = 0.01  # Step size for h adjustment

class MovementController(threading.Thread):

    target_speed = 0.0
    target_rotation = 0.0

    locked_speed = False
    locked_rotation = False

    killed = False
    
    snapshot_request = False  # Flag to request a snapshot

    K_p_h = 1.5  # Default K_p value
    K_d_h = 0.15  # Default K_d value
    
    K_p_w = 3.5
    K_d_w = 0.5
    
    h_des = 0.40

    def __init__(self):
        threading.Thread.__init__(self)

        # Inizializza pygame
        pygame.init()
        # Crea una finestra (necessaria per ricevere eventi da tastiera)
        self.screen = pygame.display.set_mode((500, 500))
        pygame.display.set_caption("Controls")

        self.font = pygame.font.SysFont(None, 48)
        self.clock = pygame.time.Clock()

    def stop(self):
        self.killed = True

    def destroy(self):
        pygame.quit()

    def run(self):
        print("STARTING PYGAME CONTROL")
        while not self.killed:
            for event in pygame.event.get():
                if event.type == pygame.QUIT or pygame.key.get_pressed()[pygame.K_ESCAPE]:
                    self.stop()
                    break

            pygame.event.pump()  # aggiorna lo stato dei tasti
            keys = pygame.key.get_pressed()
            
            if keys[pygame.K_p]:
                self.snapshot_request = not self.snapshot_request  # Toggle snapshot request

            if keys[pygame.K_1]:
                self.locked_speed = not self.locked_speed
            if keys[pygame.K_2]:
                self.locked_rotation = not self.locked_rotation

            # Adjust K_p_h and K_d_h
            if keys[pygame.K_h]:
                self.K_p_h += STEP_KP
            if keys[pygame.K_l]:
                self.K_p_h = max(0, self.K_p_h - STEP_KP)  # Ensure K_p_h doesn't go below 0
            if keys[pygame.K_b]:
                self.K_d_h += STEP_KD
            if keys[pygame.K_m]:
                self.K_d_h = max(0, self.K_d_h - STEP_KD)  # Ensure K_d_h doesn't go below 0
                
            # Adjust K_p_w and K_d_w
            if keys[pygame.K_r]:
                self.K_p_w += STEP_KP
            if keys[pygame.K_t]:
                self.K_p_w = max(0, self.K_p_w - STEP_KP)  # Ensure K_p_w doesn't go below 0
            if keys[pygame.K_f]:
                self.K_d_w += STEP_KD
            if keys[pygame.K_g]:
                self.K_d_w = max(0, self.K_d_w - STEP_KD)  # Ensure K_d_w doesn't go below 0

            # Adjust h_des
            if keys[pygame.K_y]:
                self.h_des += STEP_h
            if keys[pygame.K_u]:
                self.h_des = max(0, self.h_des - STEP_h)  # Ensure h_des doesn't go below 0

            # Controllo input UP/DOWN
            if keys[pygame.K_UP] or keys[pygame.K_w]:
                self.target_speed += STEP_SPEED
            elif keys[pygame.K_DOWN] or keys[pygame.K_s]:
                self.target_speed -= STEP_SPEED
            else:
                # Ritorno graduale verso zero
                if not self.locked_speed:
                    if abs(self.target_speed) < RETURN_SPEED:
                        self.target_speed = 0
                    elif self.target_speed > 0:
                        self.target_speed -= RETURN_SPEED
                    elif self.target_speed < 0:
                        self.target_speed += RETURN_SPEED

            # Controllo input LEFT/RIGHT
            if keys[pygame.K_LEFT] or keys[pygame.K_a]:
                self.target_rotation += STEP_ROTATION
            elif keys[pygame.K_RIGHT] or keys[pygame.K_d]:
                self.target_rotation -= STEP_ROTATION
            else:
                # Ritorno graduale verso zero
                if not self.locked_rotation:
                    if abs(self.target_rotation) < RETURN_ROTATION:
                        self.target_rotation = 0
                    elif self.target_rotation > 0:
                        self.target_rotation -= RETURN_ROTATION
                    elif self.target_rotation < 0:
                        self.target_rotation += RETURN_ROTATION
            
            # Limita il target speed
            self.target_speed = np.clip(self.target_speed, CLIP_SPEED[0], CLIP_SPEED[1])  # Limita tra -10 e 10
            self.target_rotation = np.clip(self.target_rotation, CLIP_ROTATION[0], CLIP_ROTATION[1])
            
            # --- Disegno ---
            self.screen.fill((30, 30, 30))  # sfondo scuro

            # Render del testo
            text_speed = self.font.render(f"Speed (W or S): {self.target_speed:.2f}", True, (255, 255, 255))
            self.screen.blit(text_speed, (75, 50))  # Y = 80

            text_rotation = self.font.render(f"Rotat (A or D): {self.target_rotation:.2f}", True, (255, 255, 255))
            self.screen.blit(text_rotation, (75, 50 + text_speed.get_height() + 10))  # 10px spacing

            text_kp = self.font.render(f"Kp height (H or L): {self.K_p_h:.2f}", True, (255, 255, 255))
            self.screen.blit(text_kp, (75, 50 + 2 * (text_speed.get_height() + 10)))

            text_kd = self.font.render(f"Kd height (B or M): {self.K_d_h:.3f}", True, (255, 255, 255))
            self.screen.blit(text_kd, (75, 50 + 3 * (text_speed.get_height() + 10)))

            text_kp_w = self.font.render(f"Kp w (R or T): {self.K_p_w:.2f}", True, (255, 255, 255))
            self.screen.blit(text_kp_w, (75, 50 + 4 * (text_speed.get_height() + 10)))

            text_kd_w = self.font.render(f"Kd w (F or G): {self.K_d_w:.3f}", True, (255, 255, 255))
            self.screen.blit(text_kd_w, (75, 50 + 5 * (text_speed.get_height() + 10)))
            
            text_h_des = self.font.render(f"h des (Y or U): {self.h_des:.2f}", True, (255, 255, 255))
            self.screen.blit(text_h_des, (75, 50 + 6 * (text_speed.get_height() + 10)))

            text_lock = self.font.render(f"Locks: speed (1), rotat (2)", True, (255, 255, 255))
            self.screen.blit(text_lock, (75, 50 + 7 * (text_speed.get_height() + 10)))

            pygame.display.flip()
            self.clock.tick(60)
        print("STOPPING PYGAME CONTROL")
        self.destroy()