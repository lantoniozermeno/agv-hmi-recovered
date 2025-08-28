import cv2
import numpy as np
import glob
import os
import sys
import yaml

# --------------------------------------------------
# 1) Parámetros del patrón de ajedrez (chessboard)
# --------------------------------------------------
board_size  = (7, 10)   # número de esquinas internas (columnas×filas)
square_size = 0.02      # tamaño en metros (p.ej. 2 cm)

# --------------------------------------------------
# 2) Prepara los puntos 3D (objpoints) del tablero (Z=0)
# --------------------------------------------------
objp = np.zeros((board_size[0]*board_size[1], 3), np.float32)
objp[:, :2] = np.indices(board_size).T.reshape(-1, 2)
objp *= square_size

objpoints = []  # se almacenarán los puntos 3D
imgpoints = []  # se almacenarán los puntos 2D detectados

# --------------------------------------------------
# 3) Carga todas las imágenes del directorio
# --------------------------------------------------
# ¡Aquí cambias la ruta para que apunte al folder real dentro del contenedor!
# Supongamos que tus PNG están en /docker-share/calibration_chess/*.png
ruta = '/docker-share/calibration_chess/*.png'
images = glob.glob(ruta)

# Debug: imprime la ruta y cuántos archivos encontró
print(f"Buscando imágenes en: {ruta}")
print(f"Se encontraron {len(images)} archivos con extensión .png")

if not images:
    print(f"No se encontraron imágenes en: {ruta}")
    sys.exit(1)

# --------------------------------------------------
# 4) Detecta esquinas para cada imagen
# --------------------------------------------------
first_gray = None
for fname in images:
    img = cv2.imread(fname)
    if img is None:
        print(f"  [!] No se pudo leer la imagen: {fname}")
        continue

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if first_gray is None:
        first_gray = gray

    ret, corners = cv2.findChessboardCorners(gray, board_size, None)
    if ret:
        objpoints.append(objp)
        corners2 = cv2.cornerSubPix(
            gray, corners,
            winSize=(11, 11),
            zeroZone=(-1, -1),
            criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                      30, 0.001)
        )
        imgpoints.append(corners2)

        # Visualizar esquinas detectadas
        cv2.drawChessboardCorners(img, board_size, corners2, ret)
        cv2.imshow('Corners', img)
        cv2.waitKey(100)
    else:
        print(f"  [!] No se detectaron esquinas en: {fname}")

cv2.destroyAllWindows()

if not objpoints or not imgpoints:
    print("No se encontró ningún patrón (chessboard) en las imágenes.")
    sys.exit(1)

# --------------------------------------------------
# 5) Obtén las dimensiones de la imagen (imageSize)
# --------------------------------------------------
h, w = first_gray.shape[:2]
img_shape = (w, h)

# --------------------------------------------------
# 6) Calibra la cámara con OpenCV
# --------------------------------------------------
ret, K, D, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, img_shape, None, None
)

print(f"\nReprojection error: {ret:.5f}")
print("Camera matrix (K):\n", K)
print("Distortion coeffs (D):\n", D.ravel())

# --------------------------------------------------
# 7) Calcula el error medio de reproyección (opcional)
# --------------------------------------------------
mean_error = 0
for i in range(len(objpoints)):
    img_pts2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, D)
    error = cv2.norm(imgpoints[i], img_pts2, cv2.NORM_L2) / len(img_pts2)
    mean_error += error
mean_error /= len(objpoints)
print(f"Mean reprojection error: {mean_error:.5f}\n")

# --------------------------------------------------
# 8) Guarda resultados en un archivo YAML
# --------------------------------------------------
data = {
    'image_width':  w,
    'image_height': h,
    'camera_name': 'my_camera',
    'camera_matrix': {
        'rows': 3, 'cols': 3,
        'data': K.flatten().tolist()
    },
    'distortion_model': 'plumb_bob',
    'distortion_coefficients': {
        'rows': 1, 'cols': len(D.ravel()),
        'data': D.ravel().tolist()
    },
    'rectification_matrix': {
        'rows': 3, 'cols': 3,
        'data': [1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0,
                 0.0, 0.0, 1.0]
    },
    'projection_matrix': {
        'rows': 3, 'cols': 4,
        'data': [
            float(K[0, 0]), float(K[0, 1]), float(K[0, 2]), 0.0,
            float(K[1, 0]), float(K[1, 1]), float(K[1, 2]), 0.0,
            float(K[2, 0]), float(K[2, 1]), float(K[2, 2]), 0.0
        ]
    }
}

with open('camera_calib.yaml', 'w') as f:
    yaml.dump(data, f)

print("Archivo 'camera_calib.yaml' guardado con éxito.")


# # import cv2, numpy as np, glob, os, sys

# # board_size = (11, 8)   # AJÚSTALO a tu patron (square_count_x-1, square_count_y-1)
# # square_size = 0.02

# # objp = np.zeros((board_size[0]*board_size[1], 3), np.float32)
# # objp[:, :2] = np.indices(board_size).T.reshape(-1, 2)
# # objp *= square_size

# # objpoints = []
# # imgpoints = []

# # ruta = '/docker-share/calibration_chess/*.png'
# # images = glob.glob(ruta)
# # if not images:
# #     print("No hay imágenes en:", ruta)
# #     sys.exit(1)

# # first_gray = None
# # for fname in images:
# #     img = cv2.imread(fname)
# #     if img is None:
# #         print(f"No se pudo leer {fname}")
# #         continue

# #     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
# #     if first_gray is None:
# #         first_gray = gray

# #     # PRUEBA CON FLAGS:
# #     flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
# #     ret, corners = cv2.findChessboardCorners(gray, board_size, flags)
# #     print(f"{os.path.basename(fname)} → ret={ret}")

# #     if ret:
# #         objpoints.append(objp)
# #         corners2 = cv2.cornerSubPix(
# #             gray, corners, (11, 11), (-1, -1),
# #             criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
# #         )
# #         imgpoints.append(corners2)
# #         cv2.drawChessboardCorners(img, board_size, corners2, ret)
# #         cv2.imshow('Corners', img)
# #         cv2.waitKey(100)

# # cv2.destroyAllWindows()

# # if not objpoints:
# #     print("Aún no se detecta el patrón con board_size =", board_size)
# #     sys.exit(1)

# # h, w = first_gray.shape[:2]
# # ret, K, D, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, (w, h), None, None)
# # print("Calibración completada con ret=", ret)

# import cv2
# import glob
# import os

# # Cambia esta ruta a donde tengas UNA foto en la que creas que 
# # el tablero sale completo y bien centrado (sin recortes).
# ruta_imagen = '/docker-share/calibration_chess/2.png'
# img = cv2.imread(ruta_imagen)
# gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

# # Prueba con varios tamaños de “board_size” para ver cuál devuelve ret=True.
# # Ajusta el rango según tu impresión: si tu tablero tiene entre 5 y 12 cuadros
# # (blancos+negros) en cada dimensión, prueba col y row de 4 a 11.
# encontrado = False
# for cols in range(4, 13):
#     for rows in range(4, 13):
#         # Se pasa el número de esquinas internas = cuadros_totales - 1
#         ret, corners = cv2.findChessboardCorners(
#             gray, (cols - 1, rows - 1),
#             cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
#         )
#         if ret:
#             print(f"¡Patrón detectado!  Cuadros totales = ({cols}, {rows})  ⇒  board_size = ({cols-1}, {rows-1})")
#             encontrado = True

# if not encontrado:
#     print("No se detectó el patrón con ningún board_size entre (3..11)x(3..11). " 
#           + "Quizá la foto no muestre todo el tablero o hay un recorte fuerte.")


