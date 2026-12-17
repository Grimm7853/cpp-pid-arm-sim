import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("flight_data.csv")
plt.figure(figsize=(10, 5))
plt.plot(df["time"], df["target"], "r--", label="Target Angle (deg)")
plt.plot(df["time"], df["measured"], color="lightgray", alpha=0.7, label="Noisy Encoder")
plt.plot(df["time"], df["true_angle"], "b-", linewidth=2, label="True Arm Angle (deg)")
plt.axvline(x=4.0, color="orange", linestyle=":", label="External Bump (t=4s)")
plt.xlabel("Time (s)")
plt.ylabel("Angle (degrees)")
plt.title("C++ PID Arm Control over UDP")
plt.legend()
plt.grid(True)
plt.savefig("pid_result.png")
print("Saved pid_result.png! Click it in the sidebar to view.")
