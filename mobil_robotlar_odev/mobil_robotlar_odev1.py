import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import random # Bunu en tepeye ekle

class Environment:
    def __init__(self):
        self.width = 100.0
        self.height = 100.0
        self.start = np.array([10.0, 10.0])
        self.goal = np.array([95.0, 95.0]) 
        self.obstacles = []
        
        num_obs = random.randint(10, 15) # En az 10 kuralına uygun
        max_attempts = 200
        attempts = 0
        
        # Engellerin iç içe geçmesini engelleyen kontrol fonksiyonu
        def check_overlap(new_obs, existing_obs, margin=4.0):
            nx, ny, nw, nh = new_obs
            for ex, ey, ew, eh in existing_obs:
                # Eğer yeni engel eskisiyle kesişiyorsa (margin payı ile birlikte)
                if not (nx + nw + margin < ex or nx - margin > ex + ew or
                        ny + nh + margin < ey or ny - margin > ey + eh):
                    return True
            return False

        # Rastgele engel yerleştirme döngüsü
        while len(self.obstacles) < num_obs and attempts < max_attempts:
            attempts += 1
            w = random.uniform(8, 15) 
            h = random.uniform(8, 15)
            x = random.uniform(5, self.width - w - 5)
            y = random.uniform(5, self.height - h - 5)
            
            new_obs = (x, y, w, h)
            
            dist_to_start = np.hypot(x + w/2 - self.start[0], y + h/2 - self.start[1])
            dist_to_goal = np.hypot(x + w/2 - self.goal[0], y + h/2 - self.goal[1])
            
            # Hem başlangıca/hedefe uzak olsun, hem de diğer engellerle kesişmesin
            if dist_to_start > 20 and dist_to_goal > 20:
                if not check_overlap(new_obs, self.obstacles):
                    self.obstacles.append(new_obs)
                
        # Harita sınırları
        self.obstacles.extend([
            (-2, -2, 2, self.height + 4),                   
            (-2, -2, self.width + 4, 2),                    
            (self.width, -2, 2, self.height + 4),           
            (-2, self.height, self.width + 4, 2)            
        ])

    def draw(self, ax):
        ax.set_xlim(0, self.width)
        ax.set_ylim(0, self.height)
        ax.plot(self.start[0], self.start[1], 'go', markersize=8, label='Başlangıç')
        ax.plot(self.goal[0], self.goal[1], 'ro', markersize=8, label='Hedef')
        for obs in self.obstacles:
            rect = patches.Rectangle((obs[0], obs[1]), obs[2], obs[3], linewidth=1, edgecolor='black', facecolor='gray')
            ax.add_patch(rect)

class Robot:
    def __init__(self, x, y, theta):
        # Gerçek konum (Ground Truth)
        self.x = x
        self.y = y
        self.theta = theta
        
    def move(self, v, omega, dt):
        """
        Non-holonomic mobil robot modeli (Unicycle model) 
        v: Doğrusal hız
        omega: Açısal hız
        dt: Zaman adımı
        """
        self.x += v * np.cos(self.theta) * dt
        self.y += v * np.sin(self.theta) * dt
        self.theta += omega * dt
# Kesişim hesaplama yardımcı fonksiyonu (İki çizgi parçasının kesişim noktası)
def get_intersect(p1, p2, p3, p4):
    x1, y1 = p1
    x2, y2 = p2
    x3, y3 = p3
    x4, y4 = p4
    
    denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if denom == 0:
        return None # Çizgiler paralel
        
    t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom
    u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom
    
    if 0 <= t <= 1 and 0 <= u <= 1:
        px = x1 + t * (x2 - x1)
        py = y1 + t * (y2 - y1)
        return (px, py)
    return None
class EKF:
    def __init__(self, x_init, y_init, theta_init):
        # Tahmin edilen durum [x, y, theta]
        self.X = np.array([x_init, y_init, theta_init], dtype=float)
        
        # P: Kovaryans Matrisi (Belirsizliğimiz - Başlangıçta biraz belirsiziz)
        self.P = np.eye(3) * 0.1 
        
        # Q: Süreç Gürültüsü (Hareket modelimizin/tekerleklerimizin hata payı)
        self.Q = np.diag([0.1, 0.1, 0.05]) ** 2
        
        # R: Ölçüm Gürültüsü (LiDAR/IMU gibi dış sensörlerin hata payı)
        self.R = np.diag([0.5, 0.5, 0.1]) ** 2
        
    def predict(self, v, omega, dt):
        """1. ADIM: Tekerlek hızlarıyla (Dead Reckoning) yeni konumu tahmin et."""
        theta = self.X[2]
        
        # Durum geçiş matrisi (Jacobian)
        F = np.array([
            [1.0, 0.0, -v * np.sin(theta) * dt],
            [0.0, 1.0,  v * np.cos(theta) * dt],
            [0.0, 0.0,  1.0]
        ])
        
        # Matematiksel tahmin (Kinematik model)
        self.X[0] += v * np.cos(theta) * dt
        self.X[1] += v * np.sin(theta) * dt
        self.X[2] += omega * dt
        
        # Belirsizliği (P) artır
        self.P = F @ self.P @ F.T + self.Q
        
    def update(self, z):
        """2. ADIM: Sensörlerden gelen veriyle tahmini düzelt."""
        H = np.eye(3) 
        
        # İnovasyon (Beklediğimiz yer ile sensörün ölçtüğü yer arasındaki fark)
        y = z - (H @ self.X)
        y[2] = np.arctan2(np.sin(y[2]), np.cos(y[2])) 
        
        # S: İnovasyon Kovaryansı (Toplam hata)
        S = H @ self.P @ H.T + self.R
        
        # K: Kalman Kazancı 
        K = self.P @ H.T @ np.linalg.inv(S)
        
        # Durumu (X) ve Belirsizliği (P) güncelle
        self.X = self.X + (K @ y)
        self.P = (np.eye(3) - K @ H) @ self.P
        
        return self.X

class Lidar:
    def __init__(self, num_rays=45, max_range=20.0, noise_std=0.1):
        self.num_rays = num_rays
        self.max_range = max_range
        self.noise_std = noise_std # Sensör gürültüsü (Standart sapma)
        
    def scan(self, robot_x, robot_y, robot_theta, obstacles):
        """Etraftaki engelleri tarar ve gürültülü mesafe ölçümleri döndürür."""
        angles = np.linspace(0, 2*np.pi, self.num_rays, endpoint=False) + robot_theta
        measurements = []
        hit_points = [] # Görselleştirme için çarpma noktaları
        
        for angle in angles:
            # Işının gidebileceği maksimum nokta
            ray_end_x = robot_x + self.max_range * np.cos(angle)
            ray_end_y = robot_y + self.max_range * np.sin(angle)
            p1 = (robot_x, robot_y)
            p2 = (ray_end_x, ray_end_y)
            
            closest_dist = self.max_range
            closest_point = (ray_end_x, ray_end_y)
            
            # Işını tüm engellerin 4 kenarıyla test et
            for obs in obstacles:
                ox, oy, w, h = obs
                corners = [(ox, oy), (ox+w, oy), (ox+w, oy+h), (ox, oy+h)]
                for i in range(4):
                    p3 = corners[i]
                    p4 = corners[(i+1)%4]
                    
                    intersect = get_intersect(p1, p2, p3, p4)
                    if intersect:
                        dist = np.hypot(intersect[0]-robot_x, intersect[1]-robot_y)
                        if dist < closest_dist:
                            closest_dist = dist
                            closest_point = intersect
            
            # Gerçek ölçüme GÜRÜLTÜ (Gaussian Noise) ekle
            noisy_dist = closest_dist + np.random.normal(0, self.noise_std)
            noisy_dist = np.clip(noisy_dist, 0.0, self.max_range) # Eksiye düşmesini engelle
            
            measurements.append(noisy_dist)
            hit_points.append(closest_point)
            
        return angles, measurements, hit_points
    
    def process_data(self, hit_points, distances):
        """LiDAR verisini filtreler ve engelleri kümelere ayırır."""
        # 1. Filtreleme (Moving Average)
        filtered_distances = []
        window_size = 3
        for i in range(len(distances)):
            start_idx = max(0, i - window_size//2)
            end_idx = min(len(distances), i + window_size//2 + 1)
            window = distances[start_idx:end_idx]
            filtered_distances.append(np.mean(window))
            
        # 2. Engel Kümeleme (Mesafe Tabanlı Eşikleme)
        clusters = []
        current_cluster = []
        threshold = 3.0  # 3 metreden yakın noktalar aynı kümede sayılır
        
        for i in range(len(hit_points)):
            if distances[i] >= self.max_range - 1.0:
                continue # Maksimum menzildeki (boşluk) okumaları atla
                
            if not current_cluster:
                current_cluster.append(hit_points[i])
            else:
                dist = np.hypot(hit_points[i][0] - current_cluster[-1][0], 
                                hit_points[i][1] - current_cluster[-1][1])
                if dist < threshold:
                    current_cluster.append(hit_points[i])
                else:
                    clusters.append(current_cluster)
                    current_cluster = [hit_points[i]]
                    
        if current_cluster:
            clusters.append(current_cluster)
            
        return filtered_distances, clusters

class IMUAndEncoder:
    def __init__(self, v_noise_std=0.1, omega_noise_std=0.05):
        self.v_noise_std = v_noise_std
        self.omega_noise_std = omega_noise_std
        
    def read(self, true_v, true_omega):
        """Gerçek hız komutlarını alıp gürültülü (hatalı) okumalar döndürür."""
        noisy_v = true_v + np.random.normal(0, self.v_noise_std)
        noisy_omega = true_omega + np.random.normal(0, self.omega_noise_std)
        return noisy_v, noisy_omega
class APFController:
    def __init__(self, k_att=1.5, k_rep=400.0, d0=10.0):
        self.k_att = k_att  
        self.k_rep = k_rep  
        self.d0 = d0        
        self.prev_omega = 0.0 
        
        # Sıkışma (Local Minima) Algılama için Geçmiş Konum Hafızası
        self.history = []

    def compute_commands(self, robot_x, robot_y, robot_theta, goal_x, goal_y, lidar_hit_points, lidar_distances, max_range):
        fx_att = self.k_att * (goal_x - robot_x)
        fy_att = self.k_att * (goal_y - robot_y)
        
        dist_to_goal = np.hypot(goal_x - robot_x, goal_y - robot_y)
        if dist_to_goal > 0:
            fx_att = (fx_att / dist_to_goal) * min(dist_to_goal, 5.0)
            fy_att = (fy_att / dist_to_goal) * min(dist_to_goal, 5.0)

        fx_rep = 0.0
        fy_rep = 0.0
        
        for i, dist in enumerate(lidar_distances):
            if dist < self.d0 and dist < max_range - 1.0:
                hx, hy = lidar_hit_points[i]
                angle_to_obs = np.arctan2(hy - robot_y, hx - robot_x)
                
                force = self.k_rep * (1.0 / dist - 1.0 / self.d0) * (1.0 / (dist ** 2))
                
                fx_rep -= force * np.cos(angle_to_obs)
                fy_rep -= force * np.sin(angle_to_obs)
                
                # Teğetsel (Kaçış) Kuvveti
                angle_diff = angle_to_obs - robot_theta
                angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
                sign = np.sign(angle_diff) if angle_diff != 0 else 1.0
                tangent_dir = angle_to_obs - (sign * np.pi / 2.5) 
                
                fx_rep += force * 0.8 * np.cos(tangent_dir)
                fy_rep += force * 0.8 * np.sin(tangent_dir)

        fx_total = fx_att + fx_rep
        fy_total = fy_att + fy_rep

        target_theta = np.arctan2(fy_total, fx_total)
        angle_diff = target_theta - robot_theta
        angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
        
        raw_omega = 3.0 * angle_diff
        v = 4.0 * np.cos(angle_diff) 
        
        v = np.clip(v, 0.0, 5.0) 
        raw_omega = np.clip(raw_omega, -2.5, 2.5)
        
        # --- SIKIŞMA (STUCK) KURTARMA ALGORİTMASI ---
        self.history.append((robot_x, robot_y))
        if len(self.history) > 50:
            self.history.pop(0) # Sadece son 50 adımı tut
            
        if len(self.history) == 50:
            # 50 adım önceki konum ile şu anki konum arasındaki mesafe
            dist_traveled = np.hypot(self.history[-1][0] - self.history[0][0], 
                                     self.history[-1][1] - self.history[0][1])
            
            if dist_traveled < 1.5: # 50 adımda 1.5 metreden az gittiyse sıkışmıştır!
                v = 1.0       # Yavaşça ileri git
                raw_omega = 2.5 # Ve çok sert sağa/sola dönerek tuzağı kır
                self.history.clear() # Hafızayı temizle ki sürekli dönmesin

        omega = 0.6 * raw_omega + 0.4 * self.prev_omega
        self.prev_omega = omega
        
        return v, omega, dist_to_goal

    
# --- NİHAİ TEST BÖLÜMÜ VE HATA ANALİZİ ---
if __name__ == "__main__":
    env = Environment()
    
    # 1. GERÇEK ROBOT
    robot = Robot(env.start[0], env.start[1], theta=np.pi/4) 
    
    # 2. SENSÖRLER VE FİLTRE
    lidar = Lidar(num_rays=45, max_range=20.0, noise_std=0.1) 
    imu_encoder = IMUAndEncoder(v_noise_std=0.3, omega_noise_std=0.1) # Tekerlekler hatalı ölçüm yapacak
    ekf = EKF(x_init=env.start[0], y_init=env.start[1], theta_init=np.pi/4) # Akıllı tahminci
    
    # 3. DEAD RECKONING (Kör Tahmin - Sadece hatalı tekerlekler)
    dr_x, dr_y, dr_theta = env.start[0], env.start[1], np.pi/4
    
    apf = APFController()
    
    # Veri Kayıt Listeleri (Grafikler için)
    history_true_x, history_true_y = [], []
    history_dr_x, history_dr_y = [], []
    history_ekf_x, history_ekf_y = [], []
    history_time = []
    
    plt.ion()
    fig, ax = plt.subplots(figsize=(8, 8))
    dt = 0.1
    t = 0.0
    
    try:
        while True:
            # --- 1. ÇEVREYİ ALGILA VE KARAR VER (GERÇEK DÜNYA) ---
            angles, distances, hit_points = lidar.scan(robot.x, robot.y, robot.theta, env.obstacles)
            
            # YENİ: Veriyi filtrele ve kümele
            filtered_distances, obstacle_clusters = lidar.process_data(hit_points, distances)
            
            # Son okunan LiDAR verilerini grafik için sakla (döngü kırılınca son frame'i çizeceğiz)
            final_raw_distances = distances
            final_filtered_distances = filtered_distances
            final_angles = angles
            v_cmd, omega_cmd, dist_to_goal = apf.compute_commands(
                robot.x, robot.y, robot.theta, 
                env.goal[0], env.goal[1], 
                hit_points, distances, lidar.max_range
            )
            
            if dist_to_goal < 2.0:
                print("Hedefe başarıyla ulaşıldı! Hata analizi grafikleri hazırlanıyor...")
                break 
                
            # --- 2. SENSÖR OKUMALARI VE FÜZYON (EKF) ---
            # Enkoderden gelen gürültülü (hatalı) hız okumaları
            v_noisy, omega_noisy = imu_encoder.read(v_cmd, omega_cmd)
            
            # A) Dead Reckoning Güncellemesi (Sadece tekerlek verisiyle kör uçuş)
            dr_x += v_noisy * np.cos(dr_theta) * dt
            dr_y += v_noisy * np.sin(dr_theta) * dt
            dr_theta += omega_noisy * dt
            
            # B) EKF Tahmin Adımı (Predict)
            ekf.predict(v_noisy, omega_noisy, dt)
            
            # C) EKF Güncelleme Adımı (Update - LiDAR'ın konum tahmini simülasyonu)
            # Not: Gerçekte LiDAR nokta bulutu eşleştirme (ICP) yapar, burada basitleştirip gürültülü konum alıyoruz
            z_lidar = np.array([
                robot.x + np.random.normal(0, 0.2), 
                robot.y + np.random.normal(0, 0.2), 
                robot.theta + np.random.normal(0, 0.05)
            ])
            ekf_state = ekf.update(z_lidar)
            
            # --- 3. FİZİKSEL HAREKET VE KAYIT ---
            robot.move(v_cmd, omega_cmd, dt)
            t += dt
            
            history_true_x.append(robot.x)
            history_true_y.append(robot.y)
            history_dr_x.append(dr_x)
            history_dr_y.append(dr_y)
            history_ekf_x.append(ekf_state[0])
            history_ekf_y.append(ekf_state[1])
            history_time.append(t)
            
            # --- 4. CANLI ANİMASYON ---
            ax.clear()
            env.draw(ax)
            ax.plot(history_true_x, history_true_y, 'b-', alpha=0.6, label='Gerçek Rota')
            ax.plot(history_ekf_x, history_ekf_y, 'g--', alpha=0.8, label='EKF Tahmini')
            ax.plot(robot.x, robot.y, 'bo', markersize=8)
            
            # Robotun baktığı yön
            front_x = robot.x + 3.0 * np.cos(robot.theta)
            front_y = robot.y + 3.0 * np.sin(robot.theta)
            ax.plot([robot.x, front_x], [robot.y, front_y], 'r-', linewidth=3)
            
            # LiDAR ışınlarını geri getirdik!
            for i in range(len(angles)):
                hx, hy = hit_points[i]
                if distances[i] < lidar.max_range - 1.0:
                    ax.plot([robot.x, hx], [robot.y, hy], 'r-', alpha=0.3)
                    ax.plot(hx, hy, 'ro', markersize=2)
            
            plt.title("Otonom Navigasyon ve Sensör Füzyonu (Çalışıyor...)")
            plt.legend(loc='upper left')
            plt.grid(True)
            plt.pause(0.01) 
            
    except Exception as e:
        print("Simülasyon kesildi:", e)
        
    plt.ioff()
    plt.close() # Animasyon penceresini kapat
    
    # ==========================================
    # --- 5. RAPOR İÇİN HATA ANALİZİ VE SENSÖR GRAFİKLERİ ---
    # ==========================================
    true_traj = np.array(list(zip(history_true_x, history_true_y)))
    ekf_traj = np.array(list(zip(history_ekf_x, history_ekf_y)))
    dr_traj = np.array(list(zip(history_dr_x, history_dr_y)))
    
    ekf_errors = np.linalg.norm(true_traj - ekf_traj, axis=1)
    dr_errors = np.linalg.norm(true_traj - dr_traj, axis=1)
    
    rmse_ekf = np.sqrt(np.mean(ekf_errors**2))
    rmse_dr = np.sqrt(np.mean(dr_errors**2))
    
    # --- 1. PENCERE: Rota ve Planlanan Yol Karşılaştırması ---
    fig1, ax1 = plt.subplots(figsize=(10, 8))
    env.draw(ax1)
    # Planlanan Global Yol (Başlangıçtan hedefe kuş uçuşu referans rotası)
    ax1.plot([env.start[0], env.goal[0]], [env.start[1], env.goal[1]], 'k:', linewidth=2, label='Planlanan Global Yol')
    
    ax1.plot(history_true_x, history_true_y, 'b-', linewidth=2, label='Gerçek Rota (Ground Truth)')
    ax1.plot(history_dr_x, history_dr_y, 'r--', linewidth=2, label='Dead Reckoning')
    ax1.plot(history_ekf_x, history_ekf_y, 'g-.', linewidth=2, label='EKF (Füzyon)')
    ax1.set_title("Şekil 1: 2B Ortamda Robot Yol Planı ve Lokalizasyon Performansı")
    ax1.legend(loc='upper left')
    ax1.grid(True)
    fig1.tight_layout()
    
    # --- 2. PENCERE: Zaman Boyunca Konum Hatası ---
    fig2, ax2 = plt.subplots(figsize=(10, 6))
    ax2.plot(history_time, dr_errors, 'r--', label=f'Dead Reckoning RMSE: {rmse_dr:.2f}m')
    ax2.plot(history_time, ekf_errors, 'g-', linewidth=2, label=f'EKF RMSE: {rmse_ekf:.2f}m')
    ax2.set_title("Şekil 2: Lokalizasyon Yöntemlerinin Zaman Bazlı Konum Hatası (RMSE) Analizi")
    ax2.set_xlabel("Zaman (s)")
    ax2.set_ylabel("Hata (Metre)")
    ax2.legend()
    ax2.grid(True)
    fig2.tight_layout()

    # --- 3. PENCERE: LiDAR Ham vs Filtrelenmiş Veri ---
    fig3, ax3 = plt.subplots(figsize=(10, 6))
    angles_deg = np.degrees(final_angles)
    ax3.plot(angles_deg, final_raw_distances, 'r-', alpha=0.5, label='Ham Gürültülü Veri')
    ax3.plot(angles_deg, final_filtered_distances, 'b-', linewidth=2, label='Filtrelenmiş Veri (Moving Avg)')
    ax3.set_title("Şekil 3: LiDAR Ham Verisi ve Hareketli Ortalama (Moving Avg) Filtresi Karşılaştırması")
    ax3.set_xlabel("LiDAR Açısı (Derece)")
    ax3.set_ylabel("Ölçülen Mesafe (Metre)")
    ax3.set_ylim(0, lidar.max_range + 2)
    ax3.legend()
    ax3.grid(True)
    fig3.tight_layout()
    
    plt.show() # Üç pencereyi aynı anda ekrana getirir