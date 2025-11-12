📘 Overview

This project presents an AI-powered satellite dish tracking system designed specifically for Unmanned Aerial Vehicles (UAVs).
The system automatically aligns a dish toward the nearest ground station to maintain a stable and direct communication link, without relying solely on the received signal strength.

⚙️ Key Features

GPS-Based Orientation: The system determines the optimal dish direction using GPS coordinates of both the UAV and the ground station).

Neural Network Integration: An AI model predicts and fine-tunes the dish angle for maximum signal strength.

Dual Tracking Mode:

GPS-Only Mode: For environments where the ground station RF signal is weak or unavailable.

Signal-Feedback Mode: When a valid ground signal is detected, the system refines alignment for higher precision.

High Accuracy: Successfully tested in dynamic conditions with continuous tracking during UAV or vehicle motion.

🧠 Technical Details

AI Model Training: Implemented in Python using Google Colab and trained on a dataset of GPS coordinates and corresponding optimal dish angles.

Microcontroller Control: The physical dish is managed via Arduino IDE, which adjusts motor positions in real time based on AI predictions.

Communication Workflow:

The UAV collects GPS data.

The AI model predicts the best alignment angle.

Arduino controls the motors to reorient the dish automatically.

🚀 Real-World Testing


Tested using SuhailSat as the reference satellite (acting as a ground station).

The dish was mounted on a moving vehicle, automatically maintaining alignment with the satellite without depending on received signal feedback, purely via GPS.

Achieved high accuracy and stable signal acquisition even during movement and vehicle rotation.



🧩 Tools & Technologies

Python (Google Colab) – AI model training and prediction

TensorFlow / Keras – Neural network framework
Gradio / deploy model (GUI) and  easy to test model 


Arduino IDE – Motor control and signal feedback handling

GPS Module – Position tracking


DC Motors – Dish orientation control

📸 ![WhatsApp Image 2025-11-12 at 3 17 04 PM](https://github.com/user-attachments/assets/30aafdae-bf2c-4999-829f-711844ce761b)


the Dish with arduino and all sensors
![WhatsApp Image 2025-11-12 at 3 17 41 PM](https://github.com/user-attachments/assets/7b8af249-5705-4eaf-9f8c-9478c4c583e6)
![WhatsApp Image 2025-11-12 at 3 17 58 PM](https://github.com/user-attachments/assets/a49012ab-9295-4a8b-a47b-a7f62ef38a54)

Dish mounted on the vehicle
![WhatsApp Image 2025-11-12 at 3 11 08 PM](https://github.com/user-attachments/assets/33e07724-96b5-4cc0-b41f-6e1bc8fc9718)
Captured satellite signal and quality measurement



![WhatsApp Image 2025-11-12 at 3 23 03 PM](https://github.com/user-attachments/assets/bf6c3f8e-d9d6-424e-9bc4-12038620c8bd)

🔗 Dataset and Code

dataset/ – Contains the GPS–Angle dataset used for training.

python_model/ – Google Colab code for AI model training and prediction.


arduino_code/ – Arduino code for dish motor control and integration.

🧭 Future Work

Integrate real-time video transmission through the aligned link.

Add autonomous re-calibration using live signal feedback.

Expand dataset with more satellite and ground station positions.

👨‍💻 Author

Hussein Azeez
Engineer & AI Systems Developer
🚀 Focused on AI-driven communication and control systems for UAVs and smart automation.
