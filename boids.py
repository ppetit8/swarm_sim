import pygame
import random
import math

# --- Parameters ---
import os

# Fullscreen mode flag (set via env var BOIDS_FULLSCREEN=1)
FULLSCREEN = os.getenv("BOIDS_FULLSCREEN", "0") == "1"

# Default window size (will be overridden in fullscreen mode)
WIDTH, HEIGHT = 900, 900

# Number of drones (can be overridden by env var BOIDS_N)
N_DRONES = int(os.getenv("BOIDS_N", "120"))

# Random obstacles configuration (env overridable)
RANDOM_OBS_COUNT = int(os.getenv("BOIDS_RANDOM_OBS", "8"))
RANDOM_OBS_MIN_R = int(os.getenv("BOIDS_RANDOM_OBS_MIN_R", "18"))
RANDOM_OBS_MAX_R = int(os.getenv("BOIDS_RANDOM_OBS_MAX_R", "44"))
# Refresh interval range for regenerating random obstacles ("higher cycles" = shorter intervals)
OBS_REFRESH_MIN_MS = int(os.getenv("BOIDS_OBS_REFRESH_MIN_MS", "3000"))
OBS_REFRESH_MAX_MS = int(os.getenv("BOIDS_OBS_REFRESH_MAX_MS", "7000"))

MIN_SPEED = 2.0       
MAX_SPEED = 4.0       
MAX_FORCE = 0.15      
VISION_RADIUS = 60
MIN_RADIUS = 18       # increased minimum separation at spawn and for separation behavior

COHESION_STRENGTH = 0.002
ALIGNMENT_STRENGTH = 0.05
SEPARATION_STRENGTH = 1.6  # stronger separation force
HARD_AVOID_RADIUS = MIN_RADIUS * 1.5  # strictly avoid closer than this

TURN_LIMIT = 0.2  

# OBSTACLES will be set dynamically in main() based on actual screen size
OBSTACLES = []

# --- Utility ---
def limit_vector(vx, vy, max_val):
    mag = math.hypot(vx, vy)
    if mag > max_val:
        vx, vy = vx / mag * max_val, vy / mag * max_val
    return vx, vy

def dist(ax, ay, bx, by):
    return math.hypot(ax - bx, ay - by)

def generate_random_obstacles(width, height, count, rmin, rmax):
    obstacles = []
    attempts = 0
    max_attempts = max(count * 200, 2000)
    margin = 60 + int(HARD_AVOID_RADIUS)
    while len(obstacles) < count and attempts < max_attempts:
        r = random.randint(rmin, rmax)
        x = random.randint(margin + r, width - margin - r)
        y = random.randint(margin + r, height - margin - r)
        # ensure not overlapping with existing obstacles' safety zones
        ok = True
        for (ox, oy, orad) in obstacles:
            if dist(x, y, ox, oy) < (r + orad + HARD_AVOID_RADIUS * 1.5):
                ok = False
                break
        if ok:
            obstacles.append((x, y, r))
        attempts += 1
    return obstacles

# --- Drone class ---
class Drone:
    def __init__(self, x=None, y=None):
        self.x = x if x is not None else random.uniform(0, WIDTH)
        self.y = y if y is not None else random.uniform(0, HEIGHT)
        angle = random.uniform(0, 2*math.pi)
        self.vx = math.cos(angle) * (MIN_SPEED + (MAX_SPEED-MIN_SPEED)/2)
        self.vy = math.sin(angle) * (MIN_SPEED + (MAX_SPEED-MIN_SPEED)/2)

    def update(self):
        self.x += self.vx
        self.y += self.vy

        # Wrap around
        if self.x < 0: self.x = WIDTH
        if self.x > WIDTH: self.x = 0
        if self.y < 0: self.y = HEIGHT
        if self.y > HEIGHT: self.y = 0

        # Enforce obstacle no-go zones strictly: if inside safety, push out and redirect
        for ox, oy, r in OBSTACLES:
            safety_r = r + HARD_AVOID_RADIUS
            d = dist(self.x, self.y, ox, oy)
            if d < safety_r and d > 0:
                # move to edge of safety zone
                overlap = safety_r - d
                nx = (self.x - ox) / d
                ny = (self.y - oy) / d
                self.x += nx * overlap
                self.y += ny * overlap
                # Aerodynamic response: remove inward velocity component (no bouncing)
                v_dot_n = self.vx * nx + self.vy * ny
                if v_dot_n < 0:
                    # remove the inward component so drone no longer has velocity towards obstacle
                    self.vx = self.vx - v_dot_n * nx
                    self.vy = self.vy - v_dot_n * ny
                # add a gentle outward bias so it moves away over time
                self.vx += nx * 0.12
                self.vy += ny * 0.12

    def draw(self, screen):
        angle = math.atan2(self.vy, self.vx)
        size = 10
        points = [
            (self.x + math.cos(angle) * size, self.y + math.sin(angle) * size),
            (self.x + math.cos(angle + 2.5) * size * 0.5, self.y + math.sin(angle + 2.5) * size * 0.5),
            (self.x + math.cos(angle - 2.5) * size * 0.5, self.y + math.sin(angle - 2.5) * size * 0.5),
        ]
        pygame.draw.polygon(screen, (0, 200, 255), points)

    def flock(self, drones, target_pos):
        avg_vx, avg_vy = 0, 0
        avg_x, avg_y = 0, 0
        sep_x, sep_y = 0, 0
        total, total_sep = 0, 0

        for other in drones:
            if other is self:
                continue
            d = dist(self.x, self.y, other.x, other.y)
            if d < VISION_RADIUS:
                avg_vx += other.vx
                avg_vy += other.vy
                avg_x += other.x
                avg_y += other.y
                total += 1
                if d < MIN_RADIUS and d > 0:
                    factor = ((MIN_RADIUS - d) / MIN_RADIUS) ** 2
                    sep_x += (self.x - other.x) / d * factor
                    sep_y += (self.y - other.y) / d * factor
                    total_sep += 1

        ax, ay = 0, 0
        if total > 0:
            avg_vx /= total
            avg_vy /= total
            ax += (avg_vx - self.vx) * ALIGNMENT_STRENGTH
            ay += (avg_vy - self.vy) * ALIGNMENT_STRENGTH

            avg_x /= total
            avg_y /= total
            ax += (avg_x - self.x) * COHESION_STRENGTH
            ay += (avg_y - self.y) * COHESION_STRENGTH

        if total_sep > 0:
            sep_x /= total_sep
            sep_y /= total_sep
            ax += sep_x * SEPARATION_STRENGTH
            ay += sep_y * SEPARATION_STRENGTH

        # Hard collision avoidance: strong repulsion when inside HARD_AVOID_RADIUS
        for other in drones:
            if other is self:
                continue
            d = dist(self.x, self.y, other.x, other.y)
            if d > 0 and d < HARD_AVOID_RADIUS:
                # Repulsion vector magnitude grows sharply as distance decreases
                repulse = ((HARD_AVOID_RADIUS - d) / HARD_AVOID_RADIUS) ** 2 * 2.0
                ax += (self.x - other.x) / d * repulse
                ay += (self.y - other.y) / d * repulse

        # Target following
        tx, ty = target_pos
        ax += (tx - self.x) * 0.001
        ay += (ty - self.y) * 0.001

        # Obstacle avoidance with lookahead (predictive) and stronger repulsion
        LOOKAHEAD = 20  # pixels to look ahead along current velocity
        for ox, oy, r in OBSTACLES:
            # predictive position
            future_x = self.x + self.vx / max(1.0, math.hypot(self.vx, self.vy)) * LOOKAHEAD
            future_y = self.y + self.vy / max(1.0, math.hypot(self.vx, self.vy)) * LOOKAHEAD
            d = dist(future_x, future_y, ox, oy)
            safe_margin = r + HARD_AVOID_RADIUS
            if d < safe_margin and d > 0:
                # Strong repulsion scaling with penetration depth
                penetration = (safe_margin - d) / safe_margin
                avoid_strength = 2.5 * (penetration ** 1.5)
                ax += (future_x - ox) / d * avoid_strength
                ay += (future_y - oy) / d * avoid_strength

        # Apply acceleration with turn limit
        ax = max(min(ax, TURN_LIMIT), -TURN_LIMIT)
        ay = max(min(ay, TURN_LIMIT), -TURN_LIMIT)
        self.vx += ax
        self.vy += ay

        # Speed limits
        speed = math.hypot(self.vx, self.vy)
        if speed > MAX_SPEED:
            self.vx, self.vy = self.vx / speed * MAX_SPEED, self.vy / speed * MAX_SPEED
        elif speed < MIN_SPEED:
            self.vx, self.vy = self.vx / speed * MIN_SPEED, self.vy / speed * MIN_SPEED

# --- Initialize drones with safe spacing ---
def spawn_drones(n):
    drones = []
    attempts = 0
    # allow more attempts when spacing is larger
    max_attempts = max(n * 500, 5000)
    while len(drones) < n and attempts < max_attempts:
        x, y = random.uniform(0, WIDTH), random.uniform(0, HEIGHT)
        # keep distance from other drones and obstacles' safety zones
        clear_drones = all(dist(x, y, d.x, d.y) >= MIN_RADIUS for d in drones)
        clear_obs = True
        if clear_drones:
            for ox, oy, r in OBSTACLES:
                if dist(x, y, ox, oy) < r + HARD_AVOID_RADIUS + MIN_RADIUS:
                    clear_obs = False
                    break
        if clear_drones and clear_obs:
            drones.append(Drone(x, y))
        attempts += 1
    if len(drones) < n:
        print(f"Spawned {len(drones)} of requested {n} drones (increase area or lower MIN_RADIUS)")
    return drones

# --- Main loop ---
def main():
    global WIDTH, HEIGHT, OBSTACLES
    
    pygame.init()
    
    # Setup display with optional fullscreen
    if FULLSCREEN:
        screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
        WIDTH, HEIGHT = screen.get_size()
    else:
        screen = pygame.display.set_mode((WIDTH, HEIGHT))
    
    pygame.display.set_caption("Flying-Wing Drone Swarm (Safe & Robust)")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 30)
    
    # Update obstacle positions based on actual screen size
    # Start with a couple of anchors, then add random obstacles
    OBSTACLES = [(WIDTH//3, HEIGHT//3, 30), (WIDTH*2//3, HEIGHT*2//3, 40)]
    OBSTACLES += generate_random_obstacles(WIDTH, HEIGHT, RANDOM_OBS_COUNT, RANDOM_OBS_MIN_R, RANDOM_OBS_MAX_R)

    # Timer for refreshing random obstacles
    next_obs_refresh = pygame.time.get_ticks() + random.randint(OBS_REFRESH_MIN_MS, OBS_REFRESH_MAX_MS)

    drones = spawn_drones(N_DRONES)
    target_pos = (WIDTH//2, HEIGHT//2)
    
    # Random target mode
    random_mode = False
    next_target_time = 0  # time in milliseconds when to switch target
    
    running = True
    while running:
        screen.fill((20, 20, 30))

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_r:
                    random_mode = not random_mode
                    if random_mode:
                        # Initialize random mode with immediate target switch
                        next_target_time = pygame.time.get_ticks()
                        print("Random mode: ON")
                    else:
                        print("Random mode: OFF")
            elif event.type == pygame.MOUSEBUTTONDOWN:
                target_pos = event.pos
                # Disable random mode when user clicks
                if random_mode:
                    random_mode = False
                    print("Random mode: OFF (manual target set)")
        
        # Update target position in random mode
        if random_mode:
            current_time = pygame.time.get_ticks()
            if current_time >= next_target_time:
                # Pick a random position avoiding obstacles
                margin = 100  # pixels away from screen edges and obstacles
                attempts = 0
                while attempts < 50:
                    new_x = random.uniform(margin, WIDTH - margin)
                    new_y = random.uniform(margin, HEIGHT - margin)
                    # Check it's not too close to any obstacle
                    safe = True
                    for ox, oy, r in OBSTACLES:
                        if dist(new_x, new_y, ox, oy) < r + HARD_AVOID_RADIUS + 50:
                            safe = False
                            break
                    if safe:
                        target_pos = (new_x, new_y)
                        break
                    attempts += 1
                # Schedule next target switch with random interval (1-3 seconds)
                next_target_time = current_time + random.randint(500, 3000)

        # Periodically regenerate random obstacles (higher cycles)
        now_ms = pygame.time.get_ticks()
        if now_ms >= next_obs_refresh:
            # keep the two anchor obstacles and regenerate the random ones
            anchors = [(WIDTH//3, HEIGHT//3, 30), (WIDTH*2//3, HEIGHT*2//3, 40)]
            random_obs = generate_random_obstacles(WIDTH, HEIGHT, RANDOM_OBS_COUNT, RANDOM_OBS_MIN_R, RANDOM_OBS_MAX_R)
            OBSTACLES = anchors + random_obs
            next_obs_refresh = now_ms + random.randint(OBS_REFRESH_MIN_MS, OBS_REFRESH_MAX_MS)

        # Draw obstacles and their no-go safety zones (translucent red)
        for ox, oy, r in OBSTACLES:
            # safety zone
            safety_r = int(r + HARD_AVOID_RADIUS)
            s = pygame.Surface((safety_r * 2 + 4, safety_r * 2 + 4), pygame.SRCALPHA)
            pygame.draw.circle(s, (200, 40, 40, 120), (safety_r + 2, safety_r + 2), safety_r)
            screen.blit(s, (int(ox - safety_r - 2), int(oy - safety_r - 2)))
            # obstacle core
            pygame.draw.circle(screen, (200, 50, 50), (int(ox), int(oy)), r)

        # Update flocking
        for drone in drones:
            drone.flock(drones, target_pos)

        # Note: no removal on collision anymore. Hard avoidance should prevent overlaps.

        # Update and draw drones
        for drone in drones:
            drone.update()
            drone.draw(screen)

        # Draw target
        pygame.draw.circle(screen, (50, 255, 50), (int(target_pos[0]), int(target_pos[1])), 8)

        # Draw drone counter and mode status
        text = font.render(f"Drones: {len(drones)}", True, (255, 255, 255))
        screen.blit(text, (10, 10))
        
        if random_mode:
            mode_text = font.render("Random Mode: ON (Press R to disable)", True, (50, 255, 50))
            screen.blit(mode_text, (10, 40))
        else:
            mode_text = font.render("Press R for Random Mode", True, (150, 150, 150))
            screen.blit(mode_text, (10, 40))

        pygame.display.flip()
        clock.tick(60)

    pygame.quit()

if __name__ == "__main__":
    main()

