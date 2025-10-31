import os
import random
import numpy as np
import pandas as pd
import tensorflow as tf
from tensorflow import keras
from sklearn.model_selection import train_test_split
import matplotlib.pyplot as plt

# =======================
# 0. Determinism
# =======================
SEED = 42
os.environ["PYTHONHASHSEED"] = str(SEED)
os.environ["TF_DETERMINISTIC_OPS"] = "1"
random.seed(SEED)
np.random.seed(SEED)
tf.random.set_seed(SEED)

# =======================
# 1. Veri yükleme
# =======================
dataframe = pd.read_csv("/home/maxwell/mert/neural_net/model_training/datasets/neural_tune/datasets/dataset23/dataset.csv")

input_cols = ["pos_err_x","pos_err_y","pos_err_z","yaw_err","rot_mat_00","rot_mat_01","rot_mat_02","rot_mat_10","rot_mat_11","rot_mat_12","lin_vel_x","lin_vel_y","lin_vel_z","ang_vel_x","ang_vel_y","ang_vel_z"]

output_cols = ["actuator_0","actuator_1","actuator_2","actuator_3"]

X = dataframe[input_cols].values.astype(np.float32)
y = dataframe[output_cols].values.astype(np.float32)

# --- Train / Validation split ---
X_train, X_val, y_train, y_val = train_test_split(
    X, y, test_size=0.2, random_state=SEED
)

# =======================
# 2. Model
# =======================
def make_model(lr=1e-3):
    model = keras.Sequential([
        keras.layers.Input(shape=(16,)),
        keras.layers.Dense(64, activation="linear"),
        keras.layers.Dense(32, activation="linear"),
        keras.layers.Dense(len(output_cols), activation="tanh")
    ])
    optimizer = keras.optimizers.Adam(learning_rate=lr)
    model.compile(optimizer=optimizer, loss="huber", metrics=["mae"])
    return model

model = make_model()

# =======================
# 3. Callback’ler
# =======================
callbacks = [
    keras.callbacks.ReduceLROnPlateau(
        monitor='val_loss', factor=0.5, patience=30, min_lr=1e-6, verbose=1
    ),
    keras.callbacks.EarlyStopping(
        monitor='val_loss', patience=50, restore_best_weights=True, verbose=1
    )
]

# =======================
# 4. Eğitim
# =======================
history = model.fit(
    X_train, y_train,
    validation_data=(X_val, y_val),
    epochs=200,
    batch_size=1024,
    verbose=1,
    shuffle=True,
    callbacks=callbacks
)

# =======================
# 5. Test (validation set)
# =======================
val_loss, val_mae = model.evaluate(X_val, y_val, verbose=0)
print(f"✅ Validation Loss: {val_loss:.6f}, Validation MAE: {val_mae:.6f}")

# =======================
# 7. TFLite kaydetme
# =======================
converter = tf.lite.TFLiteConverter.from_keras_model(model)
tflite_model = converter.convert()
with open("df_neuraltune_nn.tflite", "wb") as f:
    f.write(tflite_model)

print("Model eğitildi ve TFLite olarak kaydedildi.")
