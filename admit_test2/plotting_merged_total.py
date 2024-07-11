import pandas as pd
import glob
import re
import matplotlib.pyplot as plt

# Define the paths to the directories containing your .txt files
path = '/home/gene/catkin_ws/src/rec_gripper_rgmc/admit_test2/'  # Change this to your directory path

# File patterns to search for
file_patterns = {
    'xc': 'isData_xc.txt',
    'Torque': 'isData_Torque.txt',
    'pr_cnt': 'isData_pr_cnt.txt',
    'error': 'isData_error.txt',
    'Fz': 'isData_Fz.txt'
}

# Dictionary to store data
data = {
    'xc': [],
    'Torque': [],
    'pr_cnt': [],
    'error': [],
    'Fz': []
}

# Regex patterns to extract the values
regex_patterns = {
    'xc': r'xc:\s*(-?\d+(\.\d+)?)',
    'Torque': r'TargetTor:\s*(-?\d+(\.\d+)?)',
    'pr_cnt': r'pr_cnt:\s*(-?\d+(\.\d+)?)',
    'error': r'error:\s*(-?\d+(\.\d+)?)',
    'Fz': r'Fz:\s*(-?\d+(\.\d+)?)'
}

# Function to read and extract values from files
def extract_values_from_files(file_pattern, regex_pattern):
    values = []
    file_list = glob.glob(path + file_pattern)
    for file in file_list:
        with open(file, 'r') as f:
            for line in f:
                match = re.search(regex_pattern, line)
                if match:
                    values.append(float(match.group(1)))
    return values

# Extract data for each type
for data_type, pattern in file_patterns.items():
    data[data_type] = extract_values_from_files(pattern, regex_patterns[data_type])

# Convert data to DataFrames
df_xc = pd.DataFrame(data['xc'], columns=['xc'])
df_torque = pd.DataFrame(data['Torque'], columns=['Torque'])
df_pr_cnt = pd.DataFrame(data['pr_cnt'], columns=['pr_cnt'])
df_error = pd.DataFrame(data['error'], columns=['error'])
df_Fz = pd.DataFrame(data['Fz'], columns=['Fz'])

# Plotting the data
plt.figure(figsize=(14, 8))

# # Plot 'xc' values
# plt.plot(df_xc.index, df_xc['xc'], label='xc values', color='blue', marker='o')
# # Plot 'Torque' values
# plt.plot(df_torque.index, df_torque['Torque'], label='Torque values', color='red', marker='s')
# # Plot 'pr_cnt' values
# plt.plot(df_pr_cnt.index, df_pr_cnt['pr_cnt'], label='pr_cnt values', color='green', marker='x')

# Plot 'xc' values
plt.plot(df_xc.index, df_xc['xc'], label='xc values', color='blue')
# Plot 'Torque' values
plt.plot(df_torque.index, df_torque['Torque'], label='Torque values', color='red')
# Plot 'pr_cnt' values
plt.plot(df_pr_cnt.index, df_pr_cnt['pr_cnt'], label='pr_cnt values', color='green')
# Plot 'pr_cnt' values
plt.plot(df_error.index, df_error['error'], label='error values', color='black')
# Plot 'Fz' values
plt.plot(df_Fz.index, 100*df_Fz['Fz'], label='Fz values', color='gold')

# Adding titles and labels
plt.title('Data from Multiple .txt Files')
plt.xlabel('Index')
plt.ylabel('Values')
plt.legend()

# Show the plot
plt.tight_layout()
plt.show()
