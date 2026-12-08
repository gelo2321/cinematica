import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3


class Robot6DOF:
    def __init__(self):
        # Tabla de Parámetros DH Estándar (en mm y radianes)
        self.dh_table = [
            {"joint": "J1 (Base)",           "d": 64.0, "a": 0.0,   "alpha": np.pi / 2, "offset": 0.0,       "min": -90, "max": 90},
            {"joint": "J2 (Hombro)",         "d": 0.0,   "a": 102.2, "alpha": 0.0,       "offset": 0.0,       "min": -90, "max": 90},
            {"joint": "J3 (Codo)",           "d": 0.0,   "a": 144.6, "alpha": 0.0,       "offset": 0.0,       "min": -90, "max": 90},
            {"joint": "J4 (Muñeca cabeceo)", "d": 0.0,   "a": 0.0,   "alpha": np.pi / 2, "offset": np.pi / 2, "min": -90, "max": 90},
            {"joint": "J5 (Muñeca giro)",    "d": 62.5,  "a": 0.0,   "alpha": 0.0,       "offset": 0.0,       "min": -90, "max": 90},
        ]

        links = [
            rtb.RevoluteDH(
                d=row["d"],
                a=row["a"],
                alpha=row["alpha"],
                offset=row["offset"],
                qlim=[np.deg2rad(row["min"]), np.deg2rad(row["max"])]
            )
            for row in self.dh_table
        ]

        self.robot = rtb.DHRobot(links, name="Brazo_5DOF_Pinza")

        # Alcance máximo estimado para escalar el gráfico 3D automáticamente
        self.max_reach = sum(abs(r["d"]) + abs(r["a"]) for r in self.dh_table)

    def forward_kinematics(self, q_deg):
        """
        Calcula la posición 3D de las 5 articulaciones y la pose final (X, Y, Z, R, P, Y).
        """
        q_rad = np.deg2rad(q_deg[:5])
        transforms = self.robot.fkine_all(q_rad)

        # Coordenadas [x, y, z] desde la base (0) hasta la muñeca/efector (5)
        points = np.array([T.t for T in transforms])

        end_effector = transforms[-1]
        pos = end_effector.t
        rpy = np.rad2deg(end_effector.rpy(order="xyz"))

        pose = {
            "x": float(pos[0]),
            "y": float(pos[1]),
            "z": float(pos[2]),
            "roll": float(rpy[0]),
            "pitch": float(rpy[1]),
            "yaw": float(rpy[2]),
        }
        return points, pose

    def inverse_kinematics(self, x, y, z, roll, pitch, yaw, q_guess_deg):
        """
        Resuelve la cinemática inversa para 5-DOF mediante Levenberg-Marquardt.
        Retorna (exito, lista_5_angulos_grados, mensaje).
        """
        target = SE3.Trans(x, y, z) * SE3.RPY(
            np.deg2rad([roll, pitch, yaw]), order="xyz"
        )
        q0 = np.deg2rad(q_guess_deg[:5])

        # Para un brazo de 5-DOF se restringen 5 grados (X, Y, Z + Pitch)
        sol = self.robot.ikine_LM(
            target, q0=q0, mask=[1, 1, 1, 0, 1, 0], joint_limits=True
        )

        if sol.success:
            q_sol_deg = np.round(np.rad2deg(sol.q), 2).tolist()
            return True, q_sol_deg, "Solución IK convergida correctamente."

        # Respaldo: resolver únicamente posición cartesiana (X, Y, Z)
        sol_pos = self.robot.ikine_LM(
            target, q0=q0, mask=[1, 1, 1, 0, 0, 0], joint_limits=True
        )
        if sol_pos.success:
            q_sol_deg = np.round(np.rad2deg(sol_pos.q), 2).tolist()
            return True, q_sol_deg, "Posición XYZ alcanzada (orientación libre)."

        return False, list(q_guess_deg[:5]), "Punto fuera del espacio de trabajo."

    @staticmethod
    def to_servo_angles(q_deg_5, gripper_deg=0.0):
        """
        Convierte los 5 ángulos cinemáticos [-90, 90] + pinza [-90, 90]
        al formato de 6 servomotores [0, 180] esperado por Arduino Mega.
        """
        all_angles = list(q_deg_5[:5]) + [gripper_deg]
        return [int(np.clip(round(angle + 90), 0, 180)) for angle in all_angles]