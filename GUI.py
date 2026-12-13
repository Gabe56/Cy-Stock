import tkinter as tk
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator
from matplotlib.patches import Circle
import socket





### Global Variables

# cybot connection variables
CYBOT_IP = "192.168.1.1"
CYBOT_PORT = 288
cybot_socket = None
receive_buffer = ""

# Object detection and classification variables
# For classifying if a scanned object is potentially an edge of a shelf or not
detected_objects = []
object_colors = {"EDGE":"blue", "OTHER":"black"}

# Cliff detection and classification variables
# Defines the approximate sensor location and setting the sensor to RANDOM which is used for any color that isnt black or white
cliff_detections = []
cliff_colors = {"FR": "black", "FL": "black", "R": "black", "L": "black"}
sensor = "RANDOM"
cliff_sensor_positions = {"FR": (4, 15), "FL": (-4, 15), "R": (15, 8), "L": (-15, 8)}

# Setting Cybot initial position
cybot_x = 0.0
cybot_y = 0.0
cybot_orientation = 90.0
cybot_positions = [(0.0, 0.0)]

# Scan data 
scan_angles = []
scan_distances = []
receiving_scan = False
target_position = None






### Set up the GUI window
# We want the GUI to be split into three frames
#1 Left side for buttons and output window
#2 Middle for test field cartesian plot
#3 Right side for PING/IR scan data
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







### Connect the cybot to the GUI
# The button states make it so you can't send commands while the Cybot isn't connected
# The connection attempt will timeout after five seconds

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






### Update matching objects and/or store a new detection
# We use the detected objects x, y, width, and object_type to update the test field
# If the object_type matches and location matches a past object, the catresian map updates with the new width
def add_detected_object(x, y, width, object_type):
    tolerance = 10
    width_tolerance = 5  

    for i, obj in enumerate(detected_objects):
        old_x, old_y, old_width, old_type = obj

        seperation = np.hypot(x-old_x, y-old_y)
        width_diff = abs(width-old_width)

        if (seperation < tolerance and object_type == old_type and width_diff < width_tolerance):
            detected_objects[i] = (x, y, width, object_type)
            return
    detected_objects.append((x, y, width, object_type))






### Updating the cartesian map with the cliff sensor info
# This implementation makes it so we aren't repeatedly placing markers when the sensor is tripped
def add_cliff_detection(x,y,sensor):
    tolerance = 3

    for old_x, old_y, old_sensor in cliff_detections:
        seperation = np.hypot(x-old_x, y-old_y)

        if seperation < tolerance:
            return

    cliff_detections.append((x,y,sensor))
    





### Recieving Cybot Data
def receive_cybot_data():
    global receive_buffer, cybot_socket, receiving_scan, target_position
    global cybot_x, cybot_y, cybot_orientation

    # recieve up to 4096 bytes of info
    try:
        data = cybot_socket.recv(4096)
        if not data:
            raise ConnectionError()

    # if not recieving data, the function will retry recieving data after 50 ms
    # we can also interact with the gui while waiting for the cybot
    except BlockingIOError:
        window.after(50, receive_cybot_data)
        return

    # if the connection fails, reset the btn states so that the only next possible step is reconnecting
    except OSError:
        cybot_socket.close()
        cybot_socket = None
        receiving_scan = False
        btn_connect.config(state=tk.NORMAL)
        btn_plot.config(state=tk.DISABLED)
        btn_auto.config(state=tk.DISABLED)
        txt_out.insert(tk.END, "CyBot disconnected\n")
        return

    text = data.decode("ascii", errors="replace")       #convert bytes to readable strings
    receive_buffer += text                              #add new info to previously unprocessed info
    txt_out.insert(tk.END, text)                        #display recieved info to output window

    map_updated = False                                 #initialize flag for cartesian map redrawing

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
        if line.startswith("BLACK,"):
            fields = line.split(",")
            sensor = line.split(",")[1].strip()

            #update the plot with detected cliffs and show in output window
            if sensor in cliff_sensor_positions:
                x, y = get_cliff_sensor_position(sensor)
                add_cliff_detection(x, y, sensor)

                txt_out.insert(tk.END, f"Cliff detected: {sensor} at ({y:.1f})\n")
                map_updated = True

            continue

        # Begin scanning
        if line == "STARTSCAN":
            receiving_scan = True
            target_position = None
            continue

        # Check if the scan is finished
        if line == "END" and receiving_scan:
            receiving_scan = False
            read_and_plot_scan_data()
            plot_detected_objects()
            continue

        try:
            # Receive object and movement coordinates and object type
            if "," in line:
                fields = line.split(",")

                if len(fields) == 4:
                    x, y, width = map(float, fields[:3])
                    object_type = fields[3].strip()

                    if not np.isfinite([x,y,width]).all(): #verify measurments are valid
                        continue
                    
                    add_detected_object(x, y, width, object_type)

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

                    target_position = (x_move, y_move)

                    plot_detected_objects()

            # Receive scan angles and distances
            else:
                angle, distance = line.split()
                angle = int(angle)
                distance = float(distance)

                # Detect the beginning of a new scan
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






### cliff sensor position for cartesian coords
def get_cliff_sensor_position(sensor):
    local_x, local_y = cliff_sensor_positions[sensor] # Get sensor's local position relative to robot center

    theta = np.radians(cybot_orientation) # Convert robot orientation to radians

    # turn local sensor location to field location
    field_x = cybot_x + local_x * np.sin(theta) + local_y * np.cos(theta)
    field_y = cybot_y - local_x * np.cos(theta) + local_y * np.sin(theta)

    return field_x, field_y






### sending commands to the cybot using socket
def send_command(command):
    if cybot_socket is None:
        return False

    try:
        cybot_socket.sendall(command.encode("ascii"))
        return True
    except OSError:
        txt_out.insert(tk.END, "Send failed\n")
        return False






### send command for the cybot to classify the shelf inventory
def send_classification():
      if send_command("c\n"):
        txt_out.insert(tk.END, "Classifcation command sent\n")







#Autonomous mode command, this was for potential future application, c code not ready for this implementation
def begin_auto_mode():
    if send_command("t\n"):
        txt_out.insert(tk.END, "Autonomous mode command sent\n")







# start a new scan and remove previous scan data
def send_scan():
    global receiving_scan, target_position

    #prevent overlapping scans 
    if receiving_scan or not send_command("h"):
        return

    scan_angles.clear()
    scan_distances.clear()

    target_position = None
    receiving_scan = True

    txt_out.insert(tk.END, "Scanning...\n")








# setup the gui for 180 degree scan data for polar plot of the scan data
def read_and_plot_scan_data():
    ax.clear()
    ax.set_thetamin(0)
    ax.set_thetamax(180)
    ax.scatter(np.radians(scan_angles), scan_distances, s=12)
    ax.set_title("CyBot Scan (distance in cm)")
    ax.grid(True)
    canvas.draw_idle()







### allow for zooming on the polar plot on the right frame of the GUI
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







### Plot detected objects started as just object plotting and but tranformed into the main function for displaying the cartesian plot
# sets up the cartesian plot, plots the cybot based on positional data, 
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
    cartesian_ax.grid(True)

    # Plot the CyBot
    if cybot_positions:
        path_x, path_y = zip(*cybot_positions)

        cartesian_ax.plot(path_x, path_y, color="red", linestyle="--", linewidth=1.5, label="Cybot Path")

    cybot_circle = Circle((cybot_x, cybot_y), radius=17, color="red", alpha=0.6, label="Cybot")
    cartesian_ax.add_patch(cybot_circle)

    # Display cybot orientation
    theta = np.radians(cybot_orientation)
    cartesian_ax.arrow(cybot_x, cybot_y, 25*np.cos(theta), 25*np.sin(theta), head_width=5, head_length=5, color="red", length_includes_head=True)


    #plot detected objects as a circle with a color corresponding to its object_type
    if detected_objects:
        
        for x, y, width, object_type in detected_objects:
            color = object_colors.get(object_type, "black")
            object_circle = Circle((x,y), radius=width/2, color=color, alpha=0.6)
            cartesian_ax.add_patch(object_circle)
            cartesian_ax.annotate(f"{object_type}\n{width:.1f} cm wide", (x, y), xytext=(5, 5), textcoords="offset points")

    else:
        cartesian_ax.text(0.5, 0.5, "No objects detected", transform=cartesian_ax.transAxes, ha="center")

    # Plot cliff sensor detections 
    for i, (x, y, sensor) in enumerate(cliff_detections):
        cartesian_ax.scatter(x, y,color="black",marker="X",s=100, zorder=3, label="Cliff detected" if i == 0 else None)
        cartesian_ax.annotate(sensor,(x, y),xytext=(5, 5),textcoords="offset points",fontsize=8, zorder=4)

    # Plot where the CyBot will go for ideal position movement
    if target_position is not None:
        x_move, y_move = target_position
        cartesian_ax.scatter(x_move, y_move, color="green", marker="x", label="Go To")
        cartesian_ax.plot([cybot_x, x_move], [cybot_y, y_move], color="green", linestyle=":", linewidth=2.5)

    cartesian_ax.autoscale_view()
    cartesian_ax.margins(0.15)
    cartesian_ax.legend()
    cartesian_canvas.draw_idle()






### reset the gui test field by clearing detected_objects, cliff_detections, cybot position, and scan data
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





# Manual movement mode commands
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








# Left frame, command window, output window, and all buttons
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

btn_confirm = tk.Button(left_frame, text="Classify Shelf", command=send_classification)
btn_confirm.grid(row=5, column=0, sticky="ew", pady=5)

btn_reset = tk.Button(left_frame, text="Reset Test Field", command=reset_gui_field)
btn_reset.grid(row=6, column=0, sticky="ew", pady=5)

lbl_txt_out = tk.Label(left_frame, text="Output Window")
lbl_txt_out.grid(row=9, column=0, sticky="w", pady=5)

txt_out = tk.Text(left_frame, height=30, width=30)
txt_out.grid(row=10, column=0, sticky="nsew", pady=5)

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








window.mainloop()
