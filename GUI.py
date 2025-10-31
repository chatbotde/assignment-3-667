import tkinter as tk
from tkinter import messagebox
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
from dynamics import vd

root = tk.Tk()
plots_data = {
    "Forces": {"x": [], "Fx": [], "Fy": [], "Fz": []},
    "Moments": {"x": [], "Mx": [], "My": [], "Mz": []},
}

def run_simulation():
    try:
        theta1s = theta1s_slider.get()
        theta1c = theta1c_slider.get()
        theta0r = theta0r_slider.get()
        theta0t = theta0t_slider.get()
        
        if (theta1c + theta1s) > theta0r:
            messagebox.showerror("Invalid Input", "θ1c + θ1s must be less than θ0.")
            return
        
        Fx, Fy, Fz, Mx, My, Mz = vd(theta1s, theta1c, theta0r, theta0t)
        current_index = len(plots_data["Forces"]["x"])  # Get the current index for the new data point
        
        # Update Forces data
        plots_data["Forces"]["x"].append(current_index)
        plots_data["Forces"]["Fx"].append(Fx)
        plots_data["Forces"]["Fy"].append(Fy)
        plots_data["Forces"]["Fz"].append(Fz)
        
        # Update Moments data
        plots_data["Moments"]["x"].append(current_index)
        plots_data["Moments"]["Mx"].append(Mx)
        plots_data["Moments"]["My"].append(My)
        plots_data["Moments"]["Mz"].append(Mz)

        update_plot(ax1, canvas1, "Forces")
        update_plot(ax2, canvas2, "Moments")

    except ValueError:
        messagebox.showerror("Invalid Input", "Please ensure all input fields are filled with valid numbers.")

def create_row(frame, from_, to, label_text, rel_y, initial_value):
    label = tk.Label(frame, text=label_text, font=('Helvetica', 14))
    label.place(relx=0.05, rely=rel_y, relwidth=0.2, relheight=0.05)

    entry = tk.Entry(frame, font=('Helvetica', 14))
    entry.place(relx=0.25, rely=rel_y, relwidth=0.15, relheight=0.05)

    slider = tk.Scale(frame, from_=from_, to=to, orient=tk.HORIZONTAL, resolution=0.001,
                      command=lambda v: on_slider_change(), font=('Helvetica', 14))
    slider.set(initial_value)
    slider.place(relx=0.5, rely=rel_y - 0.002, relwidth=0.4, relheight=0.1)  # Adjusted rely to move slider down

    min_label = tk.Label(frame, text=f"{from_:.3f}", font=('Helvetica', 14))
    min_label.place(relx=0.35, rely=rel_y, relwidth=0.1, relheight=0.05)

    max_label = tk.Label(frame, text=f"{to:.3f}", font=('Helvetica', 14))
    max_label.place(relx=0.9, rely=rel_y, relwidth=0.1, relheight=0.05)

    entry.insert(0, str(initial_value))
    entry.bind("<Return>", lambda event: update_slider_from_entry(entry, slider))

    return entry, slider

def on_slider_change():
    # Update entry values when the slider changes
    update_entry_from_slider(theta1s_slider.get(), theta1s_entry)
    update_entry_from_slider(theta1c_slider.get(), theta1c_entry)
    update_entry_from_slider(theta0r_slider.get(), theta0r_entry)
    update_entry_from_slider(theta0t_slider.get(), theta0t_entry)

    theta1s = theta1s_slider.get()
    theta1c = theta1c_slider.get()
    theta0r = theta0r_slider.get()
    
    if (theta1c + theta1s) > theta0r:
        return
    run_simulation()

def update_entry_from_slider(var, entry):
    entry.delete(0, tk.END)
    entry.insert(0, str(var))

def update_slider_from_entry(entry, slider):
    try:
        value = float(entry.get())
        slider.set(value)
    except ValueError:
        messagebox.showerror("Invalid Input", "Please enter a valid number.")

def update_plot(ax, canvas, graph_type):
    ax.clear()
    if graph_type in plots_data:
        x = plots_data[graph_type]["x"]
        if graph_type == "Forces":
            ax.plot(x, plots_data["Forces"]["Fx"], label='Fx', marker='o')
            ax.plot(x, plots_data["Forces"]["Fy"], label='Fy', marker='o')
            ax.plot(x, plots_data["Forces"]["Fz"], label='Fz', marker='o')
            ax.set_ylim(min(min(plots_data["Forces"]["Fx"]), min(plots_data["Forces"]["Fy"]), min(plots_data["Forces"]["Fz"])),
                        max(max(plots_data["Forces"]["Fx"]), max(plots_data["Forces"]["Fy"]), max(plots_data["Forces"]["Fz"])))
        elif graph_type == "Moments":
            ax.plot(x, plots_data["Moments"]["Mx"], label='Mx', marker='o')
            ax.plot(x, plots_data["Moments"]["My"], label='My', marker='o')
            ax.plot(x, plots_data["Moments"]["Mz"], label='Mz', marker='o')
            ax.set_ylim(min(min(plots_data["Moments"]["Mx"]), min(plots_data["Moments"]["My"]), min(plots_data["Moments"]["Mz"])),
                        max(max(plots_data["Moments"]["Mx"]), max(plots_data["Moments"]["My"]), max(plots_data["Moments"]["Mz"])))

    ax.set_xlim(min(x), max(x) if x else 1)  # Adjust x limits dynamically
    ax.set_title(graph_type, fontsize=16)
    ax.set_xlabel("Time Index", fontsize=14)
    ax.set_ylabel("Values", fontsize=14)
    ax.legend(fontsize=12)
    canvas.draw()

def reset_fields():
    theta1s_slider.set(2)
    theta1c_slider.set(2)
    theta0r_slider.set(4)
    theta0t_slider.set(4)
    plots_data["Forces"] = {"x": [], "Fx": [], "Fy": [], "Fz": []}
    plots_data["Moments"] = {"x": [], "Mx": [], "My": [], "Mz": []}
    ax1.clear()
    ax2.clear()
    canvas1.draw()
    canvas2.draw()

root.title("Helicopter Forces and Moments Simulator")
root.geometry("1600x1000")
root.state('zoomed')

main_frame = tk.Frame(root)
main_frame.place(relx=0.02, rely=0.05, relwidth=0.45, relheight=0.9)

theta1s_entry, theta1s_slider = create_row(main_frame, -10, 10, "θ1s (°)", 0.05, 2)
theta1c_entry, theta1c_slider = create_row(main_frame, -10, 10, "θ1c (°)", 0.15, 2)
theta0r_entry, theta0r_slider = create_row(main_frame, -10, 10, "θ0r (°)", 0.25, 4)
theta0t_entry, theta0t_slider = create_row(main_frame, -10, 10, "θ0t (°)", 0.35, 4)

run_button = tk.Button(main_frame, text="Run Simulation", command=run_simulation, font=('Helvetica', 14))
run_button.place(relx=0.05, rely=0.85, relwidth=0.2, relheight=0.06)

reset_button = tk.Button(main_frame, text="Reset", command=reset_fields, font=('Helvetica', 14))
reset_button.place(relx=0.75, rely=0.85, relwidth=0.2, relheight=0.06)

plot_frame_1 = tk.Frame(root)
plot_frame_1.place(relx=0.5, rely=0.05, relwidth=0.45, relheight=0.4)
fig1, ax1 = plt.subplots()
canvas1 = FigureCanvasTkAgg(fig1, master=plot_frame_1)
canvas1.get_tk_widget().pack(fill=tk.BOTH, expand=True)

plot_frame_2 = tk.Frame(root)
plot_frame_2.place(relx=0.5, rely=0.55, relwidth=0.45, relheight=0.4)
fig2, ax2 = plt.subplots()
canvas2 = FigureCanvasTkAgg(fig2, master=plot_frame_2)
canvas2.get_tk_widget().pack(fill=tk.BOTH, expand=True)

root.mainloop()
