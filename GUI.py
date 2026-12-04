import socket
import tkinter as tk

import numpy as np
from matplotlib.backends.backend_tkagg import (
    FigureCanvasTkAgg,
    NavigationToolbar2Tk,
)
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator


CYBOT_IP = "192.168.1.1"
CYBOT_PORT = 288
Toggle_Command = "t"

cybot_socket = None
receive_buffer = ""
receiving_scan = False

scan_angles = []
scan_distances = []
detected_objects = []

# Prototype state for a map that combines multiple CyBot positions.
cybot_x = 0.0
cybot_y = 0.0
cybot_theta = 0.0
cybot_positions = []


def connect_to_cybot():
    global cybot_socket, receive_buffer

    if cybot_socket is not None:
        return

    try:
        cybot_socket = socket.create_connection(
            (CYBOT_IP, CYBOT_PORT), timeout=5
        )
        cybot_socket.setblocking(False)
    except OSError as error:
        if cybot_socket is not None:
            cybot_socket.close()
            cybot_socket = None
        txt_out.insert(tk.END, f"Connection failed: {error}\n")
        txt_out.see(tk.END)
        return

    receive_buffer = ""
    btn_connect.config(state=tk.DISABLED)
    btn_scan.config(state=tk.NORMAL)
    txt_out.insert(tk.END, "Connected to CyBot\n")
    txt_out.see(tk.END)
    window.after(50, receive_cybot_data)


def send_command(command):
    if cybot_socket is None:
        txt_out.insert(tk.END, "Connect to CyBot first\n")
        txt_out.see(tk.END)
        return False

    try:
        cybot_socket.sendall(command.encode("ascii"))
    except OSError as error:
        txt_out.insert(tk.END, f"Send failed: {error}\n")
        txt_out.see(tk.END)
        return False

    return True


def send_scan():
    global receiving_scan, receive_buffer

    if receiving_scan or not send_command("h"):
        return

    scan_angles.clear()
    scan_distances.clear()
    detected_objects.clear()
    receive_buffer = ""
    receiving_scan = True

    btn_scan.config(state=tk.DISABLED)
    txt_out.insert(tk.END, "Scanning...\n")
    txt_out.see(tk.END)


def receive_cybot_data():
    global receive_buffer, cybot_socket, receiving_scan

    if cybot_socket is None:
        return

    try:
        data = cybot_socket.recv(4096)
        if not data:
            raise ConnectionError("CyBot disconnected")
    except BlockingIOError:
        window.after(50, receive_cybot_data)
        return
    except OSError as error:
        cybot_socket.close()
        cybot_socket = None
        receiving_scan = False
        btn_connect.config(state=tk.NORMAL)
        btn_scan.config(state=tk.DISABLED)
        txt_out.insert(tk.END, f"\n{error}\n")
        txt_out.see(tk.END)
        return

    text = data.decode("ascii", errors="replace")
    txt_out.insert(tk.END, text)
    receive_buffer += text

    # Keep a partial line until the next TCP receive.
    while "\n" in receive_buffer:
        line, receive_buffer = receive_buffer.split("\n", 1)

        if not receiving_scan:
            continue

        line = line.strip()

        # uart_receive() can echo h immediately before the first row.
        if not scan_angles and line.startswith("h"):
            line = line[1:].strip()

        if line == "END":
            receiving_scan = False
            plot_detected_objects()
            btn_scan.config(state=tk.NORMAL)
            txt_out.insert(
                tk.END, f"Plotted {len(detected_objects)} detected objects.\n"
            )
            continue

        if "," in line:
            fields = line.split(",")
            if len(fields) == 3:
                try:
                    x, y, width = map(float, fields)
                except ValueError:
                    continue

                if np.isfinite([x, y, width]).all():
                    detected_objects.append((x, y, width))
            
            continue
            if len(fields) == 2:
                try:
                    x_move, y_move = map(float, fields)
                except ValueError:
                    continue
                if np.isfinite([x_move, y_move]).all():
                    cartesian_ax.scatter(x_move, y_move, color = "green" , marker = "." , label = "Go To") # plot where the cybot will go
            continue
        fields = line.split()
        if len(fields) != 2:
            continue
        try:
            angle = int(fields[0])
            distance = float(fields[1])
        except ValueError:
            continue

        if not 0 <= angle <= 180 or angle % 2 != 0:
            continue

        if np.isfinite(distance) and distance >= 0:
            scan_angles.append(angle)
            scan_distances.append(distance)

        if angle == 180:
            plot_polar_scan()

    txt_out.see(tk.END)
    window.after(50, receive_cybot_data)


def plot_polar_scan():
    ax.clear()
    ax.set_thetamin(0)
    ax.set_thetamax(180)

    # Matplotlib takes angles in radians. Distances stay in centimeters.
    ax.scatter(np.radians(scan_angles), scan_distances, s=12)

    ax.set_title("CyBot Scan (distance in cm)")
    ax.grid(True)
    canvas.draw_idle()


def plot_detected_objects():
    cartesian_ax.clear()
    cartesian_ax.set_title("Detected Objects")
    cartesian_ax.set_xlabel("X (cm)")
    cartesian_ax.set_ylabel("Y (cm)")
    cartesian_ax.set_aspect("equal", adjustable="box")
    cartesian_ax.xaxis.set_major_locator(MultipleLocator(50))
    cartesian_ax.yaxis.set_major_locator(MultipleLocator(50))
    cartesian_ax.grid(True)

    # The scan-only main.c places the CyBot at the origin.
    cartesian_ax.scatter(0, 0, color="red", marker="^", label="CyBot")

    if detected_objects:
        x_values, y_values, widths = zip(*detected_objects)
        cartesian_ax.scatter(x_values, y_values, color="blue", s=30, label="Objects")

        for x, y, width in detected_objects:
            cartesian_ax.annotate(f"{width:.1f} cm wide", (x, y), xytext=(5, 5), textcoords="offset points")
    else:
        cartesian_ax.text(0.5, 0.5, "No objects detected", transform=cartesian_ax.transAxes, ha="center")

    cartesian_ax.margins(0.15)
    cartesian_ax.legend()
    cartesian_canvas.draw_idle()


def zoom_polar_plot(event):
    if event.inaxes != ax:
        return

    if event.button == "up":
        scale_factor = 0.8
    elif event.button == "down":
        scale_factor = 1.25
    else:
        return

    ax.set_rmax(ax.get_rmax() * scale_factor)
    canvas.draw_idle()


# Prototype map from mock scans. The mock files use meters.
def plot_cartesian():
    filenames = ["mock_data.txt", "mock_data1.txt", "mock_data2.txt"]
    x_coords = []
    y_coords = []
    mock_positions = []

    try:
        for filename in filenames:
            with open(filename, "r") as file:
                next(file)
                x, y, orientation = map(float, next(file).strip().split(","))
                mock_positions.append((x, y))
                next(file)
                next(file)

                for line in file:
                    if not line.strip():
                        continue

                    angle, distance = map(float, line.replace(",", " ").split())
                    if distance >= 2.5:
                        continue

                    total_angle = np.radians(orientation + angle - 90)
                    x_coords.append(x + distance * np.cos(total_angle))
                    y_coords.append(y + distance * np.sin(total_angle))
    except (OSError, ValueError, StopIteration) as error:
        txt_out.insert(tk.END, f"Could not read mock map data: {error}\n")
        txt_out.see(tk.END)
        return

    cartesian_ax.clear()
    cartesian_ax.scatter(
        x_coords, y_coords, color="blue", s=15, label="Scan Points"
    )

    for i, position in enumerate(mock_positions):
        cartesian_ax.scatter(
            position[0], position[1],
            color="red", marker="^", s=100,
            label=f"CyBot Scan {i + 1}",
        )

    cartesian_ax.set_title("Cy-Stock Test Field Map")
    cartesian_ax.set_xlabel("X (m)")
    cartesian_ax.set_ylabel("Y (m)")
    cartesian_ax.set_aspect("equal", adjustable="box")
    cartesian_ax.grid(True)
    cartesian_ax.legend()
    cartesian_canvas.draw_idle()


# Prototype coordinate conversion for scans taken at different poses.
def convert_to_cartesian(angles, distances, x, y, orientation):
    total_angles = np.radians(orientation + np.asarray(angles) - 90)
    distances = np.asarray(distances)
    return (
        x + distances * np.cos(total_angles),
        y + distances * np.sin(total_angles),
    )


# Prototype controls for when the firmware handles mode and movement commands.
def begin_auto_mode():
    if send_command(Toggle_Command):
        txt_out.insert(tk.END, "Autonomous mode command sent.\n")
        txt_out.see(tk.END)


# btn_forward = tk.Button(left_frame, text="Forward", command=forward)
# btn_turn_left = tk.Button(left_frame, text="Left", command=turn_left)
# btn_backward = tk.Button(left_frame, text="Backward", command=backward)
# btn_turn_right = tk.Button(left_frame, text="Right", command=turn_right)


def close_window():
    if cybot_socket is not None:
        cybot_socket.close()

    window.destroy()


window = tk.Tk()
window.title("Cy-Stock Control")
window.geometry("1400x750")
window.protocol("WM_DELETE_WINDOW", close_window)

window.rowconfigure(0, weight=1)
window.columnconfigure(0, weight=1)
window.columnconfigure(1, weight=2)
window.columnconfigure(2, weight=1)

left_frame = tk.Frame(window, padx=10, pady=10)
center_frame = tk.Frame(window, padx=10, pady=10)
right_frame = tk.Frame(window, padx=10, pady=10)

left_frame.grid(row=0, column=0, sticky="nsew")
center_frame.grid(row=0, column=1, sticky="nsew")
right_frame.grid(row=0, column=2, sticky="nsew")

left_frame.columnconfigure(0, weight=1)
left_frame.rowconfigure(9, weight=1)
center_frame.columnconfigure(0, weight=1)
center_frame.rowconfigure(1, weight=1)
right_frame.columnconfigure(0, weight=1)
right_frame.rowconfigure(1, weight=1)

lbl_txt_edit = tk.Label(left_frame, text="Command Window")
lbl_txt_edit.grid(row=0, column=0, sticky="w", pady=5)

txt_edit = tk.Text(left_frame, height=3, width=30)
txt_edit.grid(row=1, column=0, sticky="ew", pady=5)

btn_connect = tk.Button(
    left_frame, text="Connect to CyBot", command=connect_to_cybot
)
btn_connect.grid(row=2, column=0, sticky="ew", pady=5)

btn_auto = tk.Button(
    left_frame,
    text="Begin Autonomous Mode",
    command=begin_auto_mode,
    state=tk.DISABLED,
)
btn_auto.grid(row=3, column=0, sticky="ew", pady=5)

btn_scan = tk.Button(
    left_frame, text="Scan", command=send_scan, state=tk.DISABLED
)
btn_scan.grid(row=4, column=0, sticky="ew", pady=5)

btn_cartesian = tk.Button(
    left_frame, text="Generate Mock Test Field Map", command=plot_cartesian
)
btn_cartesian.grid(row=5, column=0, sticky="ew", pady=5)

lbl_txt_out = tk.Label(left_frame, text="Output Window")
lbl_txt_out.grid(row=8, column=0, sticky="w", pady=5)

txt_out = tk.Text(left_frame, height=30, width=30)
txt_out.grid(row=9, column=0, sticky="nsew", pady=5)

lbl_cartesian = tk.Label(
    center_frame, text="Test Field Map", font=("Arial", 12, "bold")
)
lbl_cartesian.grid(row=0, column=0, pady=5)

cartesian_fig = Figure(figsize=(5, 4), dpi=100)
cartesian_ax = cartesian_fig.add_subplot(111)

cartesian_canvas = FigureCanvasTkAgg(cartesian_fig, master=center_frame)
cartesian_canvas.get_tk_widget().grid(
    row=1, column=0, sticky="nsew", padx=5, pady=5
)
plot_detected_objects()

lbl_scan = tk.Label(
    right_frame, text="CyBot Scan Map", font=("Arial", 12, "bold")
)
lbl_scan.grid(row=0, column=0, pady=5)

fig = Figure(figsize=(4, 3), dpi=100)
ax = fig.add_subplot(111, projection="polar")

canvas = FigureCanvasTkAgg(fig, master=right_frame)
canvas.get_tk_widget().grid(
    row=1, column=0, sticky="nsew", padx=5, pady=5
)
canvas.mpl_connect("scroll_event", zoom_polar_plot)

toolbar_frame = tk.Frame(right_frame)
toolbar_frame.grid(row=2, column=0, sticky="ew", padx=5, pady=5)
toolbar = NavigationToolbar2Tk(canvas, toolbar_frame)
toolbar.update()

plot_polar_scan()
window.mainloop()
