import matplotlib.pyplot as plt
import pandas as pd

# Load the CSV file
df = pd.read_csv("pose-3d/gait_per_frame_1.csv")

# Set up the plot figure
plt.figure(figsize=(10, 5))

# Plot right and left hip flexion against time
plt.plot(
    df["Time_s"],
    df["R_Knee_Flexion_deg"],
    label="Right Knee Flexion",
    color="blue",
    linewidth=1.5,
)
plt.plot(
    df["Time_s"],
    df["L_Knee_Flexion_deg"],
    label="Left Knee Flexion",
    color="orange",
    linewidth=1.5,
)

# Add titles, labels, and styling
plt.title("Right and Left Knee Flexion Over Time", fontsize=14, fontweight="bold")
plt.xlabel("Time (s)", fontsize=12)
plt.ylabel("Hip Flexion Angle (deg)", fontsize=12)
plt.axhline(0, color="grey", linestyle="--", linewidth=0.8, alpha=0.7)
plt.legend(fontsize=11)
plt.grid(True, linestyle=":", alpha=0.6)

# Tight layout for neat display
plt.tight_layout()

# Save and show the plot
plt.savefig("hip_flexion_over_time.png", dpi=300)
plt.show()