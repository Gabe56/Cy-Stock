import tkinter as tk
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator
from matplotlib.patches import Circle
import socket


# cybot connection variables
CYBOT_IP = "192.168.1.1"
CYBOT_PORT = 288

cybot_socket = None
receive_buffer = ""

detected_objects = []

# Scan data storage
scan_angles = []
scan_distances = []
receiving_scan = False
target_position = None


window = tk.Tk()
window.title("Cy-Stock Control")
window.geometry("1400x750")


# Setup the GUI layout
window.rowconfigure(0, weight=1)
window.columnconfigure(0, weight=1)
window.columnconfigure(1, weight=2)
window.columnconfigure(2, weight=1)

# Left frame
left_frame = tk.Frame(window, padx=10, pady=10)
left_frame.grid(row=0, column=0, sticky="nsew")

# Center frame
center_frame = tk.Frame(window, padx=10, pady=10)
center_frame.grid(row=0, column=1, sticky="nsew")

# Right frame
right_frame = tk.Frame(window, padx=10, pady=10)
right_frame.grid(row=0, column=2, sticky="nsew")

# Config frame resizing
left_frame.columnconfigure(0, weight=1)
left_frame.rowconfigure(9, weight=1)

center_frame.columnconfigure(0, weight=1)
center_frame.rowconfigure(1, weight=1)

right_frame.columnconfigure(0, weight=1)
right_frame.rowconfigure(1, weight=1)


#Connect the cybot to the GUI
def connect_to_cybot():
    global cybot_socket, receive_buffer

    try:
        cybot_socket = socket.create_connection((CYBOT_IP, CYBOT_PORT), timeout=5)
        cybot_socket.setblocking(False)
    except OSError:
        txt_out.insert(tk.END, "Connection failed\n")
        return

    receive_buffer = ""
    txt_out.insert(tk.END, "Connected to CyBot!\n\n")

    btn_connect.config(state=tk.DISABLED)
    btn_plot.config(state=tk.NORMAL)
    btn_auto.config(state=tk.NORMAL)

    window.after(50, receive_cybot_data)


def receive_cybot_data():
    global receive_buffer, cybot_socket, receiving_scan, target_position

    try:
        data = cybot_socket.recv(4096)
        if not data:
            raise ConnectionError()

    except BlockingIOError:
        window.after(50, receive_cybot_data)
        return

    except OSError:
        cybot_socket.close()
        cybot_socket = None
        receiving_scan = False
        btn_connect.config(state=tk.NORMAL)
        btn_plot.config(state=tk.DISABLED)
        btn_auto.config(state=tk.DISABLED)
        txt_out.insert(tk.END, "CyBot disconnected\n")
        return

    text = data.decode("ascii", errors="replace")
    receive_buffer += text
    txt_out.insert(tk.END, text)

    # Separate received data into lines
    while "\n" in receive_buffer:
        line, receive_buffer = receive_buffer.split("\n", 1)
        line = line.strip()

        # Remove echoed scan command
        if receiving_scan and not scan_angles and line.startswith("h"):
            line = line[1:].strip()

        # Check if the scan is finished
        if line == "END" and receiving_scan:
            receiving_scan = False
            read_and_plot_scan_data()
            plot_detected_objects()
            continue

        try:
            # Receive object and movement coordinates
            if "," in line:
                fields = line.split(",")

                if len(fields) == 3 and receiving_scan:
                    x, y, width = map(float, fields)
                    detected_objects.append((x, y, width))

                elif len(fields) == 2:
                    x_move, y_move = map(float, fields)
                    target_position = (x_move, y_move)

                    if not receiving_scan:
                        plot_detected_objects()

            # Receive scan angles and distances
            else:
                angle, distance = line.split()
                angle = int(angle)
                distance = float(distance)

                # Detect the beginning of an automatic scan
                if angle == 0 and not receiving_scan:
                    scan_angles.clear()
                    scan_distances.clear()
                    detected_objects.clear()
                    target_position = None
                    receiving_scan = True

                if receiving_scan:
                    scan_angles.append(angle)
                    scan_distances.append(distance)

                    if angle == 180:
                        read_and_plot_scan_data()

        except ValueError:
            continue

    txt_out.see(tk.END)
    window.after(50, receive_cybot_data)

def send_command(command):
    if cybot_socket is None:
        return False

    try:
        cybot_socket.sendall(command.encode("ascii"))
        return True
    except OSError:
        txt_out.insert(tk.END, "Send failed\n")
        return False


#Autonomous mode
def begin_auto_mode():
    if send_command("t\n"):
        txt_out.insert(tk.END, "Autonomous mode command sent\n")


# Read the data sent from the cybot
def send_scan():
    global receiving_scan, receive_buffer, target_position

    if receiving_scan or not send_command("h"):
        return

    scan_angles.clear()
    scan_distances.clear()
    detected_objects.clear()

    target_position = None
    receive_buffer = ""
    receiving_scan = True

    txt_out.insert(tk.END, "Scanning...\n")


# Scan data 
def read_and_plot_scan_data():
    ax.clear()
    ax.set_thetamin(0)
    ax.set_thetamax(180)
    ax.scatter(np.radians(scan_angles), scan_distances, s=12)
    ax.set_title("CyBot Scan (distance in cm)")
    ax.grid(True)
    canvas.draw_idle()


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

# Plot objects detected 
def plot_detected_objects():
    cartesian_ax.clear()
    cartesian_ax.set_title("Detected Objects")
    cartesian_ax.set_xlabel("X (cm)")
    cartesian_ax.set_ylabel("Y (cm)")
    cartesian_ax.set_xlim(-50,50)
    cartesian_ax.set_ylim(-5,100)
    cartesian_ax.set_aspect("auto", adjustable="box")
    cartesian_ax.xaxis.set_major_locator(MultipleLocator(10))
    cartesian_ax.yaxis.set_major_locator(MultipleLocator(10))
    cartesian_ax.grid(True)

    # Plot the CyBot at the origin
    cartesian_ax.scatter(0, 0, color="red", marker="^", label="CyBot")



    if detected_objects:
        x_values, y_values, widths = zip(*detected_objects)
        

        for x, y, width in detected_objects:
            object_circle = Circle((x,y), radius=width/2, color="blue", alpha=0.6)
            cartesian_ax.add_patch(object_circle)
            cartesian_ax.set_aspect("equal")
            cartesian_ax.annotate(f"{width:.1f} cm wide", (x, y), xytext=(5, 5), textcoords="offset points")

    else:
        cartesian_ax.text(0.5, 0.5, "No objects detected", transform=cartesian_ax.transAxes, ha="center")

    # Plot where the CyBot will go
    if target_position is not None:
        x_move, y_move = target_position
        cartesian_ax.scatter(x_move, y_move, color="green", marker=".", label="Go To")

    cartesian_ax.margins(0.15)
    cartesian_ax.legend()
    cartesian_canvas.draw_idle()


# Manual mode commands
def forward():
    if not receiving_scan:
        send_command("w\n")


def turn_left():
    if not receiving_scan:
        send_command("a\n")


def backward():
    if not receiving_scan:
        send_command("s\n")


def turn_right():
    if not receiving_scan:
        send_command("d\n")


# Left frame, command window, output window, and plot buttons
lbl_txt_edit = tk.Label(left_frame, text="Command Window")
lbl_txt_edit.grid(row=0, column=0, sticky="w", pady=5)

txt_edit = tk.Text(left_frame, height=3, width=30)
txt_edit.grid(row=1, column=0, sticky="ew", pady=5)

btn_connect = tk.Button(left_frame, text="Connect to CyBot", command=connect_to_cybot)
btn_connect.grid(row=2, column=0, sticky="ew", pady=5)

btn_auto = tk.Button(left_frame, text="Auto Mode", command=begin_auto_mode, state=tk.DISABLED)
btn_auto.grid(row=3, column=0, sticky="ew", pady=5)

# Scan button
btn_plot = tk.Button(left_frame, text="Scan", command=send_scan, state=tk.DISABLED)
btn_plot.grid(row=4, column=0, sticky="ew", pady=5)

lbl_txt_out = tk.Label(left_frame, text="Output Window")
lbl_txt_out.grid(row=8, column=0, sticky="w", pady=5)

txt_out = tk.Text(left_frame, height=30, width=30)
txt_out.grid(row=9, column=0, sticky="nsew", pady=5)


# Middle Frame, used for cartesian map
lbl_cartesian = tk.Label(center_frame, text="Test Field Map", font=("Arial", 12, "bold"))
lbl_cartesian.grid(row=0, column=0, pady=5)

cartesian_fig = Figure(figsize=(5, 4), dpi=100)
cartesian_ax = cartesian_fig.add_subplot(111)

cartesian_canvas = FigureCanvasTkAgg(cartesian_fig, master=center_frame)
cartesian_canvas.get_tk_widget().grid(row=1, column=0, sticky="nsew", padx=5, pady=5)

plot_detected_objects()


# Right Frame, used for polar scan map
lbl_scan = tk.Label(right_frame, text="CyBot Scan Map", font=("Arial", 12, "bold"))
lbl_scan.grid(row=0, column=0, pady=5)

fig = Figure(figsize=(4, 3), dpi=100)
ax = fig.add_subplot(111, projection="polar")

canvas = FigureCanvasTkAgg(fig, master=right_frame)
canvas.get_tk_widget().grid(row=1, column=0, sticky="nsew", padx=5, pady=5)
canvas.mpl_connect("scroll_event", zoom_polar_plot)

toolbar_frame = tk.Frame(right_frame)
toolbar_frame.grid(row=2, column=0, sticky="ew", padx=5, pady=5)
toolbar = NavigationToolbar2Tk(canvas, toolbar_frame)
toolbar.update()

read_and_plot_scan_data()


# Movement frame, used for manual movement
movement_frame = tk.Frame(left_frame)
movement_frame.grid(row=6, column=0, pady=5)

btn_forward = tk.Button(movement_frame, text="Forward (10cm)", command=forward)
btn_forward.grid(row=0, column=1)

btn_turn_left = tk.Button(movement_frame, text="Left (90)", command=turn_left)
btn_turn_left.grid(row=1, column=0)

btn_backward = tk.Button(movement_frame, text="Backward (-10cm)", command=backward)
btn_backward.grid(row=1, column=1)

btn_turn_right = tk.Button(movement_frame, text="Right (90)", command=turn_right)
btn_turn_right.grid(row=1, column=2)


window.mainloop()