import socket
import struct
import math
import time
import tkinter as tk

# ---------- Reseau ----------
PORT = 8888
NB_DEGRES = 360
TAILLE_TRAME = 8 + NB_DEGRES * 2
SIGNATURE = b"LDAR"
SANS_MESURE = 65535

# ---------- Geometrie robot ----------
ANGLE_AVANT = 270        # centre des secteurs 5 et 6 (avant du robot)
CONE_DEBUT = 250         # 270 - 20
CONE_FIN = 290           # 270 + 20          # fin du secteur 6
SEUIL_ROUGE = 400        # mm

# ---------- Affichage ----------
TAILLE = 700
CENTRE = TAILLE // 2
MARGE = 40
ECHELLES = [1000, 2000, 4000, 8000, 12000]   # portees disponibles, en mm
portee = 4000                                 # portee courante
echelle = (TAILLE / 2 - MARGE) / portee       # pixels par mm

FOND = "#0d1117"
GRILLE = "#272d35"
GRILLE_FORTE = "#3d4651"
TEXTE = "#8b949e"
VERT = "#3fb950"
ROUGE = "#f85149"
BLEU = "#58a6ff"
ORANGE = "#d29922"

# ---------- Socket ----------
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("", PORT))
sock.setblocking(False)

# ---------- Statistiques ----------
derniere_seq = None
perdus = 0
recus = 0
t_debut = time.time()
dernier_paquet = 0

# ---------- Fenetre ----------
racine = tk.Tk()
racine.title("ECEPILOT - Vue LiDAR")
racine.configure(bg=FOND)

cadre = tk.Frame(racine, bg=FOND)
cadre.pack(padx=10, pady=10)

canvas = tk.Canvas(cadre, width=TAILLE, height=TAILLE,
                   bg=FOND, highlightthickness=0)
canvas.grid(row=0, column=0)

panneau = tk.Frame(cadre, bg="#161b22", width=260)
panneau.grid(row=0, column=1, sticky="ns", padx=(10, 0))
panneau.grid_propagate(False)


def ligne_info(parent, titre):
    tk.Label(parent, text=titre, bg="#161b22", fg=TEXTE,
             font=("Segoe UI", 8), anchor="w").pack(fill="x", padx=12,
                                                    pady=(9, 0))
    val = tk.Label(parent, text="--", bg="#161b22", fg="#e6edf3",
                   font=("Consolas", 14, "bold"), anchor="w")
    val.pack(fill="x", padx=12)
    return val


tk.Label(panneau, text="ECEPILOT", bg="#161b22", fg=BLEU,
         font=("Segoe UI", 16, "bold")).pack(pady=(15, 0))
tk.Label(panneau, text="Perception LiDAR", bg="#161b22", fg=TEXTE,
         font=("Segoe UI", 9)).pack()

bandeau = tk.Label(panneau, text="EN ATTENTE", bg="#21262d", fg=TEXTE,
                   font=("Segoe UI", 11, "bold"), pady=8)
bandeau.pack(fill="x", padx=12, pady=12)

val_avant = ligne_info(panneau, "OBSTACLE DEVANT")
val_proche = ligne_info(panneau, "POINT LE PLUS PROCHE")
val_angle = ligne_info(panneau, "ANGLE DU PLUS PROCHE")
val_points = ligne_info(panneau, "POINTS VALIDES")
val_seq = ligne_info(panneau, "TRAME")
val_hz = ligne_info(panneau, "RAFRAICHISSEMENT")
val_perdus = ligne_info(panneau, "PAQUETS PERDUS")

# ---------- Selecteur d'echelle ----------
tk.Label(panneau, text="PORTEE AFFICHEE", bg="#161b22", fg=TEXTE,
         font=("Segoe UI", 8), anchor="w").pack(fill="x", padx=12,
                                                pady=(16, 4))
barre = tk.Frame(panneau, bg="#161b22")
barre.pack(fill="x", padx=12)
boutons = {}


def changer_echelle(nouvelle):
    global portee, echelle
    portee = nouvelle
    echelle = (TAILLE / 2 - MARGE) / portee
    for p, b in boutons.items():
        actif = (p == portee)
        b.config(bg=BLEU if actif else "#21262d",
                 fg="white" if actif else TEXTE)
    dessiner_grille()


for p in ECHELLES:
    b = tk.Button(barre, text=f"{p // 1000}m", width=3, bd=0,
                  font=("Segoe UI", 9), bg="#21262d", fg=TEXTE,
                  activebackground=BLEU, activeforeground="white",
                  command=lambda v=p: changer_echelle(v))
    b.pack(side="left", padx=2)
    boutons[p] = b

tk.Label(panneau, text=f"Seuil d'alerte : {SEUIL_ROUGE} mm\n"
                       f"Cone avant : secteurs 5 et 6\n"
                       f"soit {CONE_DEBUT} a {CONE_FIN} deg",
         bg="#161b22", fg=TEXTE, font=("Segoe UI", 8),
         justify="left", anchor="w").pack(side="bottom", fill="x",
                                          padx=12, pady=12)


def polaire_vers_pixels(angle_deg, dist_mm):
    """Convertit en pixels. L'affichage est tourne pour que
    l'avant du robot (ANGLE_AVANT) pointe vers le haut de l'ecran."""
    rad = math.radians(angle_deg - ANGLE_AVANT)
    x = CENTRE + dist_mm * echelle * math.sin(rad)
    y = CENTRE - dist_mm * echelle * math.cos(rad)
    return x, y


def dans_cone_avant(angle):
    return CONE_DEBUT <= angle < CONE_FIN


def dessiner_grille():
    canvas.delete("grille")

    # Pas des cercles adapte a la portee
    pas = 500 if portee <= 4000 else 1000
    marque = 1000 if portee <= 4000 else 2000

    d = pas
    while d <= portee:
        r = d * echelle
        fort = (d % marque == 0)
        canvas.create_oval(CENTRE - r, CENTRE - r, CENTRE + r, CENTRE + r,
                           outline=GRILLE_FORTE if fort else GRILLE,
                           tags="grille")
        d += pas

    # Rayons tous les 30 deg, etiquetes avec l'angle LiDAR reel
    for a in range(0, 360, 30):
        x, y = polaire_vers_pixels(a, portee)
        canvas.create_line(CENTRE, CENTRE, x, y, fill=GRILLE, tags="grille")
        xt, yt = polaire_vers_pixels(a, portee * 1.06)
        canvas.create_text(xt, yt, text=f"{a}", fill=TEXTE,
                           font=("Consolas", 7), tags="grille")

    # Echelle graduee verticale
    d = pas
    while d <= portee:
        r = d * echelle
        canvas.create_line(CENTRE - 4, CENTRE - r, CENTRE + 4, CENTRE - r,
                           fill=TEXTE, tags="grille")
        if d % marque == 0:
            canvas.create_text(CENTRE + 24, CENTRE - r,
                               text=f"{d / 1000:g} m", fill=TEXTE,
                               font=("Consolas", 8), tags="grille")
        d += pas

    # Cercle du seuil d'alerte
    r = SEUIL_ROUGE * echelle
    canvas.create_oval(CENTRE - r, CENTRE - r, CENTRE + r, CENTRE + r,
                       outline=ROUGE, dash=(3, 3), tags="grille")

    # Zone de danger : secteur plein translucide vers le haut
    rz = portee * echelle
    canvas.create_arc(CENTRE - rz, CENTRE - rz, CENTRE + rz, CENTRE + rz,
                      start=70, extent=40, style=tk.PIESLICE,
                      outline=ORANGE, dash=(4, 4), fill="", tags="grille")

    # Fleche AVANT, vers le haut
    xa, ya = polaire_vers_pixels(ANGLE_AVANT, portee * 0.88)
    canvas.create_line(CENTRE, CENTRE, xa, ya, fill=ORANGE,
                       width=2, arrow=tk.LAST, tags="grille")
    canvas.create_text(CENTRE, 16, text="AVANT ROBOT", fill=ORANGE,
                       font=("Segoe UI", 10, "bold"), tags="grille")


def rafraichir():
    global derniere_seq, perdus, recus, dernier_paquet

    derniere = None
    while True:
        try:
            data, _ = sock.recvfrom(2048)
        except BlockingIOError:
            break
        if len(data) == TAILLE_TRAME and data[0:4] == SIGNATURE:
            derniere = data

    if derniere:
        dernier_paquet = time.time()
        alerte = bool(derniere[4] & 0x01)
        sequence = struct.unpack_from("<H", derniere, 6)[0]
        distances = struct.unpack_from(f"<{NB_DEGRES}H", derniere, 8)

        if derniere_seq is not None:
            ecart = (sequence - derniere_seq) & 0xFFFF
            if ecart > 1:
                perdus += ecart - 1
        derniere_seq = sequence
        recus += 1

        canvas.delete("points")

        nb = 0
        mini = None
        mini_avant = None

        for angle, dist in enumerate(distances):
            if dist == SANS_MESURE or dist == 0 or dist > portee:
                continue
            nb += 1
            if mini is None or dist < mini[1]:
                mini = (angle, dist)
            if dans_cone_avant(angle):
                if mini_avant is None or dist < mini_avant:
                    mini_avant = dist

            x, y = polaire_vers_pixels(angle, dist)
            if dist < SEUIL_ROUGE:
                canvas.create_oval(x - 1, y - 1, x + 1, y + 1,
                                   fill=ROUGE, outline="", tags="points")
            else:
                canvas.create_rectangle(x, y, x + 2, y + 2,
                                        fill=VERT, outline="", tags="points")

        canvas.create_oval(CENTRE - 5, CENTRE - 5, CENTRE + 5, CENTRE + 5,
                           fill=BLEU, outline="", tags="points")

        if alerte:
            bandeau.config(text="ARRET D'URGENCE", bg=ROUGE, fg="white")
        else:
            bandeau.config(text="LIAISON OK", bg="#1f6f3f", fg="white")

        val_avant.config(
            text=f"{mini_avant} mm" if mini_avant else "--",
            fg=ROUGE if (mini_avant and mini_avant < SEUIL_ROUGE) else "#e6edf3")
        val_proche.config(text=f"{mini[1]} mm" if mini else "--")
        val_angle.config(text=f"{mini[0]} deg" if mini else "--")
        val_points.config(text=str(nb))
        val_seq.config(text=f"#{sequence}")
        val_hz.config(text=f"{recus / (time.time() - t_debut):.1f} Hz")
        val_perdus.config(text=str(perdus))

    elif dernier_paquet and time.time() - dernier_paquet > 2:
        bandeau.config(text="PAS DE SIGNAL", bg="#6e4a00", fg="white")

    racine.after(50, rafraichir)


changer_echelle(portee)
rafraichir()
racine.mainloop()
