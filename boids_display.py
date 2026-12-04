import serial
import tkinter as tk
import math
import random

COM_PORT = "COM4"  # <-- Make sure this matches your ST-LINK COM port in Device Manager
BAUD_RATE = 115200

try:
    ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=0.05)
    demo_mode = False
    print(f"[OK] Opened {COM_PORT} at {BAUD_RATE} baud. Waiting for STM32 data...")
except Exception as e:
    ser = None
    demo_mode = True
    print(f"[WARN] Could not open {COM_PORT}: {e}. Running in Demo Mode.")

root = tk.Tk()
root.title("STM32 Two-Player Laser Boids" + (" [DEMO MODE]" if demo_mode else ""))
canvas = tk.Canvas(root, width=800, height=600, bg="#0f121c", highlightthickness=0)
canvas.pack()

sensor_pos = [(30, 120), (30, 480), (770, 120), (770, 480)]
demo_boids = [[random.uniform(200, 600), random.uniform(150, 450), random.uniform(-3, 3), random.uniform(-3, 3)] for _ in range(40)]
packet_count = 0

def draw_scene(lasers, p1_score, p2_score, boid_list, status_msg):
    canvas.delete("all")

    # Draw Goal Zones (Left = Player 1, Right = Player 2)
    canvas.create_oval(5, 255, 95, 345, outline="#1e64dc", width=3)
    canvas.create_oval(705, 255, 795, 345, outline="#dc3c3c", width=3)

    # Draw 4 Corner Sensor Indicators
    for idx, (sx, sy) in enumerate(sensor_pos):
        active = lasers[idx] == 1
        color = "#00ff78" if active else "#464b5a"
        r = 18 if active else 10
        canvas.create_oval(sx - r, sy - r, sx + r, sy + r, fill=color, outline="")

    # Draw Boids as oriented triangles
    for bx, by, vx, vy in boid_list:
        angle = math.atan2(vy, vx)
        p1 = (bx + math.cos(angle) * 10, by + math.sin(angle) * 10)
        p2 = (bx + math.cos(angle + 2.5) * 6, by + math.sin(angle + 2.5) * 6)
        p3 = (bx + math.cos(angle - 2.5) * 6, by + math.sin(angle - 2.5) * 6)
        canvas.create_polygon([p1, p2, p3], fill="#f0f0ff", outline="")

    # Draw Score & Status Bar
    canvas.create_text(400, 25, text=f"Player 1 (Left): {p1_score}    |    Player 2 (Right): {p2_score}",
                       fill="white", font=("Arial", 16, "bold"))
    canvas.create_text(400, 575, text=status_msg, fill="#96a0b4", font=("Arial", 13, "bold"))

def update_frame():
    global packet_count
    if demo_mode:
        for b in demo_boids:
            b[0] += b[2]; b[1] += b[3]
            if b[0] < 40 or b[0] > 760: b[2] *= -1
            if b[1] < 40 or b[1] > 560: b[3] *= -1
        draw_scene([0, 0, 0, 0], 0, 0, demo_boids, "DEMO MODE (Connect STM32 to play)")
    else:
        latest_line = ""
        while ser.in_waiting:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if raw:
                if packet_count < 3:
                    print("RX:", raw[:60])  # Prints first 3 lines in terminal to confirm connection
                if raw.startswith("S,") and "|" in raw:
                    latest_line = raw
                    packet_count += 1

        if latest_line:
            try:
                header, body = latest_line.split("|")
                parts = header.split(",")
                lasers = [int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4])]
                p1_score, p2_score = int(parts[5]), int(parts[6])
                boid_list = []
                for b_str in body.split(";"):
                    if b_str:
                        boid_list.append(list(map(int, b_str.split(","))))
                draw_scene(lasers, p1_score, p2_score, boid_list, f"Sensors [TL, BL, TR, BR]: {lasers}")
            except (ValueError, IndexError):
                pass

    root.after(16, update_frame)

# Draw initial arena immediately so screen is never blank on startup
draw_scene([0, 0, 0, 0], 0, 0, [], f"Connected to {COM_PORT} - Press BLACK RESET button on STM32 if no Boids appear")
update_frame()
root.mainloop()
if ser:
    ser.close()
