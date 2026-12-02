import tkinter as tk
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
import socket

# cybot connection variables
CYBOT_IP = "192.168.1.1"
CYBOT_PORT = 288

cybot_socket = None  # Global variable to hold the socket connection
receive_buffer = "" # Global variable to hold the received data

# are we using single character reception? if so i need to remove the \n
Toggle_Command = "t" # Change the command to match the CyBot's expected command

# current cybot position and orientation, initialized to zero
cybot_x = 0.0
cybot_y = 0.0  
cybot_theta = 0.0  

detected_objects = []  # List to hold detected objects with their classifications
cybot_positions = []  # List to hold the positions of the CyBot during scans

# Scan data storage
scan_angles = []
scan_distances = []

receiving_scan = False # Flag to indicate if scan data is currently being received
receive_job = None  # Placeholder for the receive job, if needed for scheduling

window = tk.Tk()
window.title("Cy-Stock Control")
window.geometry("1400x750")


## Setup the GUI layout with three frames: left, center, and right
# Configure the main window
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
left_frame.rowconfigure(5, weight=1)

center_frame.columnconfigure(0, weight=1)
center_frame.rowconfigure(1, weight=1)

right_frame.columnconfigure(0, weight=1)
right_frame.rowconfigure(1, weight=1)







# New scan data plotting function for polar coordinates. 
# New will be able to seperate the scan data and position/orientation data
### Connect the cybot to the GUI
def connect_to_cybot():
    global cybot_socket, receive_buffer

    if cybot_socket is not None:
        txt_out.insert(tk.END, "Already connected to CyBot\n\n")
        return

    try:
        cybot_socket = socket.create_connection((CYBOT_IP, CYBOT_PORT),timeout=5)

        cybot_socket.setblocking(False)
        receive_buffer = ""

        txt_out.insert(tk.END, "Connected to CyBot!\n\n")
        txt_out.insert(tk.END, "Ready to begin.\n\n")
        txt_out.see(tk.END)

        btn_connect.config(state=tk.DISABLED)
        btn_auto.config(state=tk.NORMAL)

        receive_cybot_data()

    except OSError as e:
        if cybot_socket is not None:
            cybot_socket.close()

        cybot_socket = None

        btn_connect.config(state=tk.NORMAL)
        btn_auto.config(state=tk.DISABLED)

        txt_out.insert(tk.END, f"Connection failed: {e}\n\n")
        txt_out.see(tk.END)


def receive_cybot_data():
    global receive_buffer, cybot_socket

    if cybot_socket is None:
        return

    try:
        data = cybot_socket.recv(4096) # receive up to 4096 bytes of data from the CyBot

        if not data:
            txt_out.insert(tk.END, "CyBot Disconnected\n\n")
            return

        receive_buffer += data.decode("utf-8") # convert bytes to string and append to buffer

    except BlockingIOError:
        pass
window.after(50, receive_cybot_data) 


def send_command(command):
    if cybot_socket is None:
        txt_out.insert(tk.END, "Not connected to CyBot\n\n")
        return False

    try:
        cybot_socket.sendall(command.encode)

        txt_out.insert(tk.END, f"Command sent: {command}\n\n")
        txt_out.see(tk.END)
        return True

    except OSError as e:
        txt_out.insert(tk.END, f"Error sending command: {e}\n\n")
        return False



### this function was the suggested and may not be correct for our implementation
def begin_auto_mode():
    global receiving_scan

    if cybot_socket is None:
        txt_out.insert(tk.END, "Not connected to CyBot\n\n")
        return

    if not send_command(Toggle_Command):
        return

    receiving_scan = True
    txt_out.insert(tk.END, "Autonomous mode started. Receiving scan data...\n\n")
    txt_out.see(tk.END)





###### change this to read the data sent from the cybot, not the mock files
def send_scan():
    global send_command
    send_command = "h\n"

    

'''
def read_and_plot_scan_data():
    filename = "mock_data.txt"

    angles = []
    distances = []

    # Opens and reads the file, skip the header
    with open(filename, "r") as file:
        next(file)

        # Separate angle and distance
        CyBot_X, CyBot_Y, Orientation = map(float, next(file).strip().split(","))
        next(file)  # Skips the blank line
        next(file)  # Skip the header line for scan data
        # this part applies specifically to the format of my mock data file, will likely change
        for line in file:
            if not line.strip():  # Skip empty lines
                continue
            angle, distance = map(float, line.strip().split(","))

            angles.append(angle)
            distances.append(distance)


    # Determine minimum and maximum scan angles
    min_angle = min(angles)
    max_angle = max(angles)

    # Convert degrees to radians
    angles = np.radians(angles)

    ax.clear()
    ax.set_thetamin(min_angle)
    ax.set_thetamax(max_angle)
    ax.plot(angles, distances, marker="o")
    ax.set_title("CyBot Distance Measurements")
    ax.grid(True)

    canvas.draw()
'''

'''
KEEP THIS FUNCTION
'''
def zoom_polar_plot(event):
    if event.inaxes != ax:
        return
    current_limit = ax.get_rmax()
    if event.button == 'up':
        scale_factor = 0.8  # Zoom in
    elif event.button == 'down':
        scale_factor = 1.25  # Zoom out
    else:
        return
    ax.set_rmax(current_limit * scale_factor)
    canvas.draw_idle()


'''
# OLD scan data plotting function, polar coordinates
def plot_data():

    filename = "mock_data.txt"

    angles = []
    distances = []

    # Opens and reads the file, skip the header
    with open(filename, "r") as file:
        next(file)

        # Separate angle and distance
        for line in file:
            angle, distance, cybot_x, cybot_y, orientation = line.replace(",", " ").split(" ")
            angles.append(float(angle))
            distances.append(float(distance))

    # Determine minimum and maximum scan angles
    min_angle = min(angles)
    max_angle = max(angles)

    # Convert degrees to radians
    angles = np.radians(angles)

    ax.clear()
    ax.set_thetamin(min_angle)
    ax.set_thetamax(max_angle)
    ax.plot(angles, distances, marker="o")
    ax.set_title("CyBot Distance Measurements")
    ax.grid(True)

    canvas.draw()
'''

#convert polar coordinates to cartesian coordinates
'''
def convert_to_cartesian(angles, distances, cybot_x, cybot_y, cybot_theta):

    x_coords = []
    y_coords = []
    orientation = cybot_theta

    for angle, distance in zip(angles, distances):

        total_angle = np.radians(orientation + angle - 90)

        x = cybot_x + distance * np.cos(total_angle)
        y = cybot_y + distance * np.sin(total_angle)

        x_coords.append(x)
        y_coords.append(y)

    return x_coords, y_coords
'''

### create a cartesian mapping function
# figure out how to plot the objects on a cartesian map
    # signify the cybot position with a triangle
    # signify the scan points with dots
    # make the map based on muliple scans, so the cybot can move around and map the area
    # Can we make specific objects based on the widths of the objects detected?
        # Objects: Tall & Wide, Short, Tall & Thin, Hole, Out of Bounds
    
'''
Detect and Avoid Object Classification:
    Short, detected by bump
    Tall & Thin, detected by ping and IR
    Tall & Wide, detected by ping and IR
    Hole, detected by cliff
    Out of bounds, detected by cliff 

Detect Shelf and Classify Inventory
    A shelf exists
        Empty, nothing on ping and IR 
        Low, ping senses but IR doesn't 
        Full, Both pping and IR 
'''


# Next goal, take a string of coordinates and object classification and plot them on the map, the existing code will change a lot. 
# parse the string of coordinates and object classification, then plot them on the map with different colors and shapes based on the classification.
# how do we define the edges of the field? when plotting the cartesian coordinates. The cliff will identify an edge at one point but not the full scope 


def plot_cartesian():

    filenames = ["mock_data.txt", "mock_data1.txt", "mock_data2.txt"]

    x_coords = []
    y_coords = []
    cybot_positions = []

    for filename in filenames:
        with open(filename, "r") as file:
            next(file)

            cybot_x, cybot_y, orientation = map(float, next(file).strip().split(","))
            cybot_positions.append((cybot_x, cybot_y))
            next(file)  # Skips the blank line
            next(file)  # Skip the header line for scan data

            for line in file:
                if not line.strip():  # Skip empty lines
                    continue

                angle, distance = line.replace(",", " ").split(" ")

                if float(distance) >= 2.5:
                    continue

                # Convert scan angle and CyBot orientation into radians
                total_angle = np.radians(float(orientation) + float(angle) - 90)

                # Calculate the global Cartesian coordinates
                object_x = float(cybot_x) + float(distance) * np.cos(total_angle)
                object_y = float(cybot_y) + float(distance) * np.sin(total_angle)

                # Store each calculated coordinate
                x_coords.append(object_x)
                y_coords.append(object_y)


    cartesian_ax.clear()
    cartesian_ax.scatter(x_coords, y_coords, color="blue", s=15, label="Scan Points")

    # Plot the scan points and the CyBot positions
    for i, position in enumerate(cybot_positions):
        cartesian_ax.scatter(position[0], position[1], color="red", marker="^", s=100, label=f"CyBot Scan {i+1}")

    cartesian_ax.set_title("Cy-Stock Test Field Map")
    cartesian_ax.set_xlabel("X Position (m)")
    cartesian_ax.set_ylabel("Y Position (m)")
    cartesian_ax.set_aspect("equal", adjustable="box")
    cartesian_ax.grid(True)
    cartesian_ax.legend()

    cartesian_canvas.draw()

'''
    

#Manual mode commands

def lbl_value(description):
    txt_out.insert(tk.END, f"{description}\n\n")


def forward():
    lbl_value("Moved Forward")


def turn_left():
    lbl_value("Turned Left")


def backward():
    lbl_value("Moved Backward")


def turn_right():
    lbl_value("Turned Right")

### Split the GUI into three frames: left, center, and right
# How should we organize the GUI layout to fit averything we need?

'''
# Left frame, command window, output window, and plot buttons
##btn_plot = tk.Button(left_frame, text="Begin Autonomous Mode", command=begin_auto_mode)
##btn_plot.grid(row=2, column=0, sticky="ew", pady=5)
lbl_txt_edit = tk.Label(left_frame, text="Command Window")
lbl_txt_edit.grid(row=0, column=0, sticky="w", pady=5)

txt_edit = tk.Text(left_frame, height=3, width=30)
txt_edit.grid(row=1, column=0, sticky="ew", pady=5)



btn_connect = tk.Button(left_frame, text="Connect to CyBot", command=connect_to_cybot, state=tk.NORMAL)
btn_connect.grid(row=2, column=0, sticky="ew", pady=5)

btn_auto = tk.Button(left_frame, text="Begin Autonomous Mode", command=begin_auto_mode, state=tk.DISABLED)
btn_auto.grid(row=3, column=0, sticky="ew", pady=5)

# New Scan button
btn_plot = tk.Button(left_frame, text="Scan", command=command)
btn_plot.grid(row=4, column=0, sticky="ew", pady=5)

# Plot Scan Data button
#btn_plot = tk.Button(left_frame, text="Plot Scan Data", command=send_scan)
#btn_plot.grid(row=3, column=0, sticky="ew", pady=5)


# Generate Cartesian Map button
btn_cartesian = tk.Button(left_frame, text="Generate Test Field Map", command=plot_cartesian)
btn_cartesian.grid(row=5, column=0, sticky="ew", pady=5)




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

cartesian_canvas.draw()


# Right Frame, used for polar scan map
lbl_scan = tk.Label(right_frame, text="CyBot Scan Map", font=("Arial", 12, "bold"))
lbl_scan.grid(row=0, column=0, pady=5)

fig = Figure(figsize=(4, 3), dpi=100)
ax = fig.add_subplot(111, projection="polar")

ax.set_title("CyBot Distance Measurements")
ax.grid(True)

canvas = FigureCanvasTkAgg(fig, master=right_frame)
canvas.get_tk_widget().grid(row=1, column=0, sticky="nsew", padx=5, pady=5)
canvas.mpl_connect("scroll_event", zoom_polar_plot) 

toolbar_frame = tk.Frame(right_frame)
toolbar_frame.grid(row=2, column=0, sticky="ew", padx=5, pady=5)
toolbar = NavigationToolbar2Tk(canvas, toolbar_frame)
toolbar.update()

canvas.draw()


### Manual Mode Buttons, backup for autonomous mode, not needed yet

# btn_forward = tk.Button(master=window, text="Forward", command=forward)
# btn_forward.grid(row=0, column=8)

# btn_turn_left = tk.Button(master=window, text="Left", command=turn_left)
# btn_turn_left.grid(row=1, column=7)

# btn_backward = tk.Button(master=window, text="Backward", command=backward)
# btn_backward.grid(row=1, column=8)

# btn_turn_right = tk.Button(master=window, text="Right", command=turn_right)
# btn_turn_right.grid(row=1, column=9)



window.mainloop()
