import tkinter as tk
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator
from matplotlib.patches import Circle
import socket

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
object_colors = {"EDGE":"blue", "OTHER":"black"}

cliff_detections = []
cliff_colors = {"BLACK":"black", "WHITE":"white"}
sensor = "RANDOM"
cliff_sensor_positions = {"FR": (4, 15), "FL": (-4, 15), "R": (13, 8), "L": (-13, 8)}

cybot_x = 0.0
cybot_y = 0.0
cybot_orientation = 90.0
cybot_positions = [(0.0, 0.0)]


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
    #btn_auto.config(state=tk.NORMAL)

    window.after(50, receive_cybot_data)


def add_detected_object(x, y, width, object_type):
    tolerance = 10
    width_tolerance = 5  #### Adjust this based on testing the scans

    for i, obj in enumerate(detected_objects):
        old_x, old_y, old_width, old_type = obj

        seperation = np.hypot(x-old_x, y-old_y)
        width_diff = abs(width-old_width)

        if (seperation < tolerance and object_type == old_type and width_diff < width_tolerance):
            detected_objects[i] = (x, y, width, object_type)
            return
    detected_objects.append((x, y, width, object_type))


def add_cliff_detection(x,y,sensor, color):
    tolerance = 2

    for old_x, old_y, old_sensor, old_color in cliff_detections:
        seperation = np.hypot(x-old_x, y-old_y)

        if seperation < tolerance and color == old_color:
            return

    cliff_detections.append((x,y,sensor, color))
    


def receive_cybot_data():
    global receive_buffer, cybot_socket, receiving_scan, target_position
    global cybot_x, cybot_y, cybot_orientation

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

    map_updated = False

    # Separate received data into lines
    while "\n" in receive_buffer:
        line, receive_buffer = receive_buffer.split("\n", 1)
        line = line.strip()

        # Remove echoed scan command
        if line and line[0] in "hwasdrt":
            line = line[1:].strip()

        if not line:
            continue

        # cliff sensor data
        if line.startswith("SHELF,"):
            fields = line.split(",")
            full_state = fields[1].strip().upper()

            if full_state in ("EMPTY", "HALF", "FULL"):
                txt_out.insert(tk.END, f"Shelf Classification: {full_state}\n\n", full_state)
            continue


        # cliff sensor data
        if line.startswith(("BLACK,", "WHITE,", "OTHER,")):
            fields = line.split(",")
            color = fields[0].strip().upper()
            sensor = fields[1].strip().upper()

            if sensor in cliff_sensor_positions:

                if color == "OTHER":
                    continue
                
                x, y = get_cliff_sensor_position(sensor)
                add_cliff_detection(x, y, sensor, color)

                txt_out.insert(tk.END, f"{color} cliff detected: {sensor} at ({x:.1f}, {y:.1f})\n")
                map_updated = True

            continue

        # Begin object detection
        if line == "STARTSCAN":
            receiving_scan = True
            target_position = None
            map_updated = True
            continue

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

                if len(fields) == 4:
                    x, y, width = map(float, fields[:3])
                    object_type = fields[3].strip()

                    if not np.isfinite([x,y,width]).all():
                        continue
                    
                    add_detected_object(x, y, width, object_type)
                    txt_out.insert(tk.END, f"Object Classification: {object_type}\n" f"Position: ({x:.1f}, {y:.1f}) cm\n" f"Width: {width:.1f} cm\n\n")

                    if not receiving_scan:
                        plot_detected_objects()

                elif len(fields) == 3:
                    orientation, x, y, =map(float, fields)

                    cybot_x = x
                    cybot_y = y
                    cybot_orientation = orientation % 360
                    
                    if cybot_positions[-1] != (cybot_x, cybot_y):
                        cybot_positions.append((cybot_x, cybot_y))
                    
                    map_updated = True
                
                elif len(fields) == 2:
                    x_move, y_move = map(float, fields)

                    if not np.isfinite([x_move, y_move]).all():
                        continue

                    target_position = (x_move, y_move)

                    plot_detected_objects()

            # Receive scan angles and distances
            else:
                angle, distance = line.split()
                angle = int(angle)
                distance = float(distance)

                # Detect the beginning of an automatic scan
                if angle == 0:
                    scan_angles.clear()
                    scan_distances.clear()
                    target_position = None
                    receiving_scan = True

                if receiving_scan:
                    scan_angles.append(angle)
                    scan_distances.append(distance)

                    if angle == 180:
                        read_and_plot_scan_data()

        except ValueError:
            continue
    if map_updated:
        plot_detected_objects()

    txt_out.see(tk.END)
    window.after(50, receive_cybot_data)

def get_cliff_sensor_position(sensor):
    local_x, local_y = cliff_sensor_positions[sensor] # Get sensor's local position relative to robot center

    theta = np.radians(cybot_orientation) # Convert robot orientation to radians

    # turn local sensor location to field location
    field_x = cybot_x + local_x * np.sin(theta) + local_y * np.cos(theta)
    field_y = cybot_y - local_x * np.cos(theta) + local_y * np.sin(theta)

    return field_x, field_y

def send_command(command):
    if cybot_socket is None:
        return False

    try:
        cybot_socket.sendall(command.encode("ascii"))
        return True
    except OSError:
        txt_out.insert(tk.END, "Send failed\n")
        return False

def send_classification():
      if send_command("c\n"):
        txt_out.insert(tk.END, "Classifcation command sent\n")


#Autonomous mode
def begin_auto_mode():
    if send_command("t\n"):
        txt_out.insert(tk.END, "Autonomous mode command sent\n")


# Read the data sent from the cybot
def send_scan():
    global receiving_scan, target_position

    if receiving_scan or not send_command("h"):
        return

    scan_angles.clear()
    scan_distances.clear()

    target_position = None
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
    #cartesian_ax.set_xlim(-50,50)
    #cartesian_ax.set_ylim(-5,100)
    cartesian_ax.set_aspect("equal", adjustable="box")
    cartesian_ax.xaxis.set_major_locator(MultipleLocator(10))
    cartesian_ax.yaxis.set_major_locator(MultipleLocator(10))
    cartesian_ax.scatter(0,0, color="yellow", marker="s", s=1000, label="Start Position (0,0)", zorder=5)
    cartesian_ax.grid(True)

    # Plot the CyBot
    if cybot_positions:
        path_x, path_y = zip(*cybot_positions)

        cartesian_ax.plot(path_x, path_y, color="red", linestyle="--", linewidth=1.5, label="Cybot Path")


    ###### Change Radius to actual cybot radius
    cybot_circle = Circle((cybot_x, cybot_y), radius=17, color="red", alpha=0.6, label="Cybot")
    cartesian_ax.add_patch(cybot_circle)

    # Display cybot orientation
    theta = np.radians(cybot_orientation)
    cartesian_ax.arrow(cybot_x, cybot_y, 25*np.cos(theta), 25*np.sin(theta), head_width=5, head_length=5, color="red", length_includes_head=True)

    if detected_objects:
        

        for x, y, width, object_type in detected_objects:
            color = object_colors.get(object_type, "black")
            object_circle = Circle((x,y), radius=width/2, color=color, alpha=0.6)
            cartesian_ax.add_patch(object_circle)
            cartesian_ax.annotate(f"{object_type}\n{width:.1f} cm wide", (x, y), xytext=(5, 5), textcoords="offset points")

    else:
        cartesian_ax.text(0.5, 0.5, "No objects detected", transform=cartesian_ax.transAxes, ha="center")

    # Plot cliff sensor detections
    displayed_colors = set()
    for x, y, sensor, color in cliff_detections:
        plot_color = cliff_colors[color]
        cartesian_ax.scatter(x, y,color=plot_color,edgecolor="black", marker="X",s=100, zorder=5, label="Cliff detected" if color not in displayed_colors else None)
        cartesian_ax.annotate(sensor,(x, y),xytext=(5, 5),textcoords="offset points",fontsize=8, zorder=7)
        displayed_colors.add(color)

    
    # Plot where the CyBot will go
    if target_position is not None:
        x_move, y_move = target_position
        cartesian_ax.scatter(x_move, y_move, color="green", marker="x", label="Go To")
        cartesian_ax.plot([cybot_x, x_move], [cybot_y, y_move], color="green", linestyle=":", linewidth=2.5)

    cartesian_ax.autoscale_view()
    cartesian_ax.margins(0.15)
    cartesian_ax.legend(markerscale=0.3)
    cartesian_canvas.draw_idle()


def reset_gui_field():
    global cybot_x, cybot_y, cybot_orientation
    global target_position, receiving_scan
    
    if cybot_socket is not None:
        send_command("r\n")
    detected_objects.clear()
    cliff_detections.clear()

    cybot_x = 0
    cybot_y = 0
    cybot_orientation = 90

    cybot_positions.clear()
    cybot_positions.append((0,0))

    scan_angles.clear()
    scan_distances.clear()

    target_position = None
    receiving_scan = False

    plot_detected_objects()
    read_and_plot_scan_data()
    txt_out.insert(tk.END, "Test Field Reset")
    txt_out.see(tk.END)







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

#btn_auto = tk.Button(left_frame, text="Auto Mode", command=begin_auto_mode, state=tk.DISABLED)
#btn_auto.grid(row=3, column=0, sticky="ew", pady=5)

# Scan button
btn_plot = tk.Button(left_frame, text="Scan", command=send_scan)
btn_plot.grid(row=3, column=0, sticky="ew", pady=5)

btn_confirm = tk.Button(left_frame, text="Classify Shelf", command=send_classification)
btn_confirm.grid(row=4, column=0, sticky="ew", pady=5)

btn_reset = tk.Button(left_frame, text="Reset Test Field", command=reset_gui_field)
btn_reset.grid(row=5, column=0, sticky="ew", pady=5)

lbl_txt_out = tk.Label(left_frame, text="Output Window")
lbl_txt_out.grid(row=9, column=0, sticky="w", pady=5)

txt_out = tk.Text(left_frame, height=30, width=30)
txt_out.grid(row=10, column=0, sticky="nsew", pady=5)

txt_out.tag_config("EMPTY", foreground="red")
txt_out.tag_config("HALF", foreground="orange")
txt_out.tag_config("FULL", foreground="green")


# Middle Frame, used for cartesian map
lbl_cartesian = tk.Label(center_frame, text="Test Field Map", font=("Arial", 12, "bold"))
lbl_cartesian.grid(row=0, column=0, pady=5)

cartesian_fig = Figure(layout="constrained", figsize=(5, 4), dpi=100)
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

read_and_plot_scan_data()


# Movement frame, used for manual movement
movement_frame = tk.Frame(left_frame)
movement_frame.grid(row=7, column=0, pady=5)

btn_forward = tk.Button(movement_frame, text="Forward (10cm)", command=forward)
btn_forward.grid(row=0, column=1)

btn_turn_left = tk.Button(movement_frame, text="Left (15)", command=turn_left)
btn_turn_left.grid(row=1, column=0)

btn_backward = tk.Button(movement_frame, text="Backward (-10cm)", command=backward)
btn_backward.grid(row=1, column=1)

btn_turn_right = tk.Button(movement_frame, text="Right (15)", command=turn_right)
btn_turn_right.grid(row=1, column=2)


window.mainloop()
# cybot connection variables
CYBOT_IP = "192.168.1.1"
CYBOT_PORT = 288

cybot_socket = None
receive_buffer = ""

detected_objects = []
object_colors = {"EDGE":"blue", "OTHER":"black"}

cliff_detections = []
cliff_colors = {"BLACK":"black", "WHITE":"white"}
sensor = "RANDOM"
cliff_sensor_positions = {"FR": (4, 15), "FL": (-4, 15), "R": (13, 8), "L": (-13, 8)}

cybot_x = 0.0
cybot_y = 0.0
cybot_orientation = 90.0
cybot_positions = [(0.0, 0.0)]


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
    #btn_auto.config(state=tk.NORMAL)

    window.after(50, receive_cybot_data)


def add_detected_object(x, y, width, object_type):
    tolerance = 10
    width_tolerance = 5  #### Adjust this based on testing the scans

    for i, obj in enumerate(detected_objects):
        old_x, old_y, old_width, old_type = obj

        seperation = np.hypot(x-old_x, y-old_y)
        width_diff = abs(width-old_width)

        if (seperation < tolerance and object_type == old_type and width_diff < width_tolerance):
            detected_objects[i] = (x, y, width, object_type)
            return
    detected_objects.append((x, y, width, object_type))


def add_cliff_detection(x,y,sensor, color):
    tolerance = 2

    for old_x, old_y, old_sensor, old_color in cliff_detections:
        seperation = np.hypot(x-old_x, y-old_y)

        if seperation < tolerance and color == old_color:
            return

    cliff_detections.append((x,y,sensor, color))
    


def receive_cybot_data():
    global receive_buffer, cybot_socket, receiving_scan, target_position
    global cybot_x, cybot_y, cybot_orientation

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

    map_updated = False

    # Separate received data into lines
    while "\n" in receive_buffer:
        line, receive_buffer = receive_buffer.split("\n", 1)
        line = line.strip()

        # Remove echoed scan command
        if line and line[0] in "hwasdrt":
            line = line[1:].strip()

        if not line:
            continue

        # cliff sensor data
        if line.startswith("SHELF,"):
            fields = line.split(",")
            full_state = fields[1].strip().upper()

            if full_state in ("EMPTY", "HALF", "FULL"):
                txt_out.insert(tk.END, f"Shelf Classification: {full_state}\n\n", full_state)
            continue


        # cliff sensor data
        if line.startswith(("BLACK,", "WHITE,", "OTHER,")):
            fields = line.split(",")
            color = fields[0].strip().upper()
            sensor = fields[1].strip().upper()

            if sensor in cliff_sensor_positions:

                if color == "OTHER":
                    continue
                
                x, y = get_cliff_sensor_position(sensor)
                add_cliff_detection(x, y, sensor, color)

                txt_out.insert(tk.END, f"{color} cliff detected: {sensor} at ({x:.1f}, {y:.1f})\n")
                map_updated = True

            continue

        # Begin object detection
        if line == "STARTSCAN":
            receiving_scan = True
            target_position = None
            map_updated = True
            continue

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

                if len(fields) == 4:
                    x, y, width = map(float, fields[:3])
                    object_type = fields[3].strip()

                    if not np.isfinite([x,y,width]).all():
                        continue
                    
                    add_detected_object(x, y, width, object_type)
                    txt_out.insert(tk.END, f"Object Classification: {object_type}\n" f"Position: ({x:.1f}, {y:.1f}) cm\n" f"Width: {width:.1f} cm\n\n")

                    if not receiving_scan:
                        plot_detected_objects()

                elif len(fields) == 3:
                    orientation, x, y, =map(float, fields)

                    cybot_x = x
                    cybot_y = y
                    cybot_orientation = orientation % 360
                    
                    if cybot_positions[-1] != (cybot_x, cybot_y):
                        cybot_positions.append((cybot_x, cybot_y))
                    
                    map_updated = True
                
                elif len(fields) == 2:
                    x_move, y_move = map(float, fields)

                    if not np.isfinite([x_move, y_move]).all():
                        continue

                    target_position = (x_move, y_move)

                    plot_detected_objects()

            # Receive scan angles and distances
            else:
                angle, distance = line.split()
                angle = int(angle)
                distance = float(distance)

                # Detect the beginning of an automatic scan
                if angle == 0:
                    scan_angles.clear()
                    scan_distances.clear()
                    target_position = None
                    receiving_scan = True

                if receiving_scan:
                    scan_angles.append(angle)
                    scan_distances.append(distance)

                    if angle == 180:
                        read_and_plot_scan_data()

        except ValueError:
            continue
    if map_updated:
        plot_detected_objects()

    txt_out.see(tk.END)
    window.after(50, receive_cybot_data)

def get_cliff_sensor_position(sensor):
    local_x, local_y = cliff_sensor_positions[sensor] # Get sensor's local position relative to robot center

    theta = np.radians(cybot_orientation) # Convert robot orientation to radians

    # turn local sensor location to field location
    field_x = cybot_x + local_x * np.sin(theta) + local_y * np.cos(theta)
    field_y = cybot_y - local_x * np.cos(theta) + local_y * np.sin(theta)

    return field_x, field_y

def send_command(command):
    if cybot_socket is None:
        return False

    try:
        cybot_socket.sendall(command.encode("ascii"))
        return True
    except OSError:
        txt_out.insert(tk.END, "Send failed\n")
        return False

def send_classification():
      if send_command("c\n"):
        txt_out.insert(tk.END, "Classifcation command sent\n")


#Autonomous mode
def begin_auto_mode():
    if send_command("t\n"):
        txt_out.insert(tk.END, "Autonomous mode command sent\n")


# Read the data sent from the cybot
def send_scan():
    global receiving_scan, target_position

    if receiving_scan or not send_command("h"):
        return

    scan_angles.clear()
    scan_distances.clear()

    target_position = None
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
    #cartesian_ax.set_xlim(-50,50)
    #cartesian_ax.set_ylim(-5,100)
    cartesian_ax.set_aspect("equal", adjustable="box")
    cartesian_ax.xaxis.set_major_locator(MultipleLocator(10))
    cartesian_ax.yaxis.set_major_locator(MultipleLocator(10))
    cartesian_ax.scatter(0,0, color="yellow", marker="s", s=1000, label="Start Position (0,0)", zorder=5)
    cartesian_ax.grid(True)

    # Plot the CyBot
    if cybot_positions:
        path_x, path_y = zip(*cybot_positions)

        cartesian_ax.plot(path_x, path_y, color="red", linestyle="--", linewidth=1.5, label="Cybot Path")


    ###### Change Radius to actual cybot radius
    cybot_circle = Circle((cybot_x, cybot_y), radius=17, color="red", alpha=0.6, label="Cybot")
    cartesian_ax.add_patch(cybot_circle)

    # Display cybot orientation
    theta = np.radians(cybot_orientation)
    cartesian_ax.arrow(cybot_x, cybot_y, 25*np.cos(theta), 25*np.sin(theta), head_width=5, head_length=5, color="red", length_includes_head=True)

    if detected_objects:
        

        for x, y, width, object_type in detected_objects:
            color = object_colors.get(object_type, "black")
            object_circle = Circle((x,y), radius=width/2, color=color, alpha=0.6)
            cartesian_ax.add_patch(object_circle)
            cartesian_ax.annotate(f"{object_type}\n{width:.1f} cm wide", (x, y), xytext=(5, 5), textcoords="offset points")

    else:
        cartesian_ax.text(0.5, 0.5, "No objects detected", transform=cartesian_ax.transAxes, ha="center")

    # Plot cliff sensor detections
    displayed_colors = set()
    for x, y, sensor, color in cliff_detections:
        plot_color = cliff_colors[color]
        cartesian_ax.scatter(x, y,color=plot_color,edgecolor="black", marker="X",s=100, zorder=5, label="Cliff detected" if color not in displayed_colors else None)
        cartesian_ax.annotate(sensor,(x, y),xytext=(5, 5),textcoords="offset points",fontsize=8, zorder=7)
        displayed_colors.add(color)

    
    # Plot where the CyBot will go
    if target_position is not None:
        x_move, y_move = target_position
        cartesian_ax.scatter(x_move, y_move, color="green", marker="x", label="Go To")
        cartesian_ax.plot([cybot_x, x_move], [cybot_y, y_move], color="green", linestyle=":", linewidth=2.5)

    cartesian_ax.autoscale_view()
    cartesian_ax.margins(0.15)
    cartesian_ax.legend(markerscale=0.3)
    cartesian_canvas.draw_idle()


def reset_gui_field():
    global cybot_x, cybot_y, cybot_orientation
    global target_position, receiving_scan
    
    if cybot_socket is not None:
        send_command("r\n")
    detected_objects.clear()
    cliff_detections.clear()

    cybot_x = 0
    cybot_y = 0
    cybot_orientation = 90

    cybot_positions.clear()
    cybot_positions.append((0,0))

    scan_angles.clear()
    scan_distances.clear()

    target_position = None
    receiving_scan = False

    plot_detected_objects()
    read_and_plot_scan_data()
    txt_out.insert(tk.END, "Test Field Reset")
    txt_out.see(tk.END)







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

#btn_auto = tk.Button(left_frame, text="Auto Mode", command=begin_auto_mode, state=tk.DISABLED)
#btn_auto.grid(row=3, column=0, sticky="ew", pady=5)

# Scan button
btn_plot = tk.Button(left_frame, text="Scan", command=send_scan)
btn_plot.grid(row=3, column=0, sticky="ew", pady=5)

btn_confirm = tk.Button(left_frame, text="Classify Shelf", command=send_classification)
btn_confirm.grid(row=4, column=0, sticky="ew", pady=5)

btn_reset = tk.Button(left_frame, text="Reset Test Field", command=reset_gui_field)
btn_reset.grid(row=5, column=0, sticky="ew", pady=5)

lbl_txt_out = tk.Label(left_frame, text="Output Window")
lbl_txt_out.grid(row=9, column=0, sticky="w", pady=5)

txt_out = tk.Text(left_frame, height=30, width=30)
txt_out.grid(row=10, column=0, sticky="nsew", pady=5)

txt_out.tag_config("EMPTY", foreground="red")
txt_out.tag_config("HALF", foreground="orange")
txt_out.tag_config("FULL", foreground="green")


# Middle Frame, used for cartesian map
lbl_cartesian = tk.Label(center_frame, text="Test Field Map", font=("Arial", 12, "bold"))
lbl_cartesian.grid(row=0, column=0, pady=5)

cartesian_fig = Figure(layout="constrained", figsize=(5, 4), dpi=100)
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

read_and_plot_scan_data()


# Movement frame, used for manual movement
movement_frame = tk.Frame(left_frame)
movement_frame.grid(row=7, column=0, pady=5)

btn_forward = tk.Button(movement_frame, text="Forward (10cm)", command=forward)
btn_forward.grid(row=0, column=1)

btn_turn_left = tk.Button(movement_frame, text="Left (15)", command=turn_left)
btn_turn_left.grid(row=1, column=0)

btn_backward = tk.Button(movement_frame, text="Backward (-10cm)", command=backward)
btn_backward.grid(row=1, column=1)

btn_turn_right = tk.Button(movement_frame, text="Right (15)", command=turn_right)
btn_turn_right.grid(row=1, column=2)


window.mainloop()
