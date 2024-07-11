import pandas as pd
import glob
import re
import matplotlib.pyplot as plt

# Define the path to the directory containing your .txt files
path = '/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/'  # Change this to your directory path

# Use glob to get all .txt files in the directory
file_list = glob.glob(path + 'isData_Torque.txt')

# Function to read and extract values from a file
def extract_values_from_file(file):
    values = []
    with open(file, 'r') as f:
        for line in f:
            match = re.search(r'TargetTor:\s*(-?\d+(\.\d+)?)', line)
            if match:
                values.append(float(match.group(1)))
    return values

# List to store all extracted values
all_values = []

# Read and extract values from each file
for file in file_list:
    values = extract_values_from_file(file)
    all_values.extend(values)  # Extend list with values from the current file

# Convert to a DataFrame for easier plotting and manipulation
df = pd.DataFrame(all_values, columns=['Torque'])

# Print the DataFrame to verify
print(df)

# Plotting the data
plt.figure(figsize=(10, 6))
plt.plot(df['Torque'], label='Torque values')

plt.title('Values from Multiple .txt Files')
plt.xlabel('Index')
plt.ylabel('Torque')
plt.legend()
plt.show()
