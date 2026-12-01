"""
spectrum.py — SwarmOS RF environment: link budget, frequency hopping, jammer models
====================================================================================
BUGFIX (design gap): jammer ka koi frequency model nahi tha — "hop" sirf
`random.random() < HOP_SUCCESS_CHANCE` coin-flip tha, aur jammed drones ka comms band
nahi hota tha (mesh-sync/links jammer ko ignore karte the).

Ab:
  * Link budget      : log-distance path loss, noise floor, SINR, logistic PER.
                       Tx power COMMS_RADIUS pe RF_LINK_MARGIN_DB margin dene ke liye
                       calibrate hoti hai — COMMS_RADIUS ka matlab ab physical hai.
  * FHSS             : shared secret key se HMAC-SHA256 hop sequence (deterministic, per
                       slot). Jammer key nahi jaanta => hop predict nahi kar sakta.
  * Jammer types     : spot (fixed channel), sweep, barrage (sab channels, power split),
                       follower (reactive — hop detect karke retune, reaction delay ke saath).
  * AFH              : swarm jammed channel ko sense karke blacklist karta hai (gossip lag
                       ke saath). Spot jammer ko AFH harata hai; follower ko tabhi jab uska
                       reaction delay hop dwell se zyada ho.
  * Comms denial     : link_up()/link_per() ab SINR se aate hain — jammed link band hota hai
                       (mesh sync nahi, cooperative ranging nahi, links draw nahi hote).

Pure Python, ursina-independent: positions sirf .x/.y/.z attributes se padhi jaati hain.
Time explicit `t` (sim clock) se aata hai — wall-clock nahi — isliye tests deterministic hain.
"""
import hashlib
import hmac
import math
import struct

from config import (
    COMMS_RADIUS, JAMMER_POSITION, JAMMER_RADIUS, FREQUENCIES, CHANNEL_MHZ, JAMMER_MODE,
    JAMMER_SPOT_CHANNEL, JAMMER_SWEEP_DWELL, JAMMER_FOLLOWER_DELAY,
    HOP_DWELL, HOP_KEY, AFH_ENABLED, AFH_LAG, AFH_BLACKLIST_SECONDS, AFH_MIN_CHANNELS,
    RF_NOISE_FLOOR_DBM, RF_PATHLOSS_EXP, RF_SNR_MIN_DB, RF_LINK_MARGIN_DB, RF_PER_SLOPE,
    SIGNAL_EMA_TAU, GNSS_JAM_RADIUS_FACTOR,
)

MID_MHZ = sum(CHANNEL_MHZ.values()) / len(CHANNEL_MHZ)
INTERFERENCE_DETECT_DB = 6.0     # jammer power noise floor se itna upar ho to channel 'bad' report hota hai


def _dist(a, b):
    return math.sqrt((a.x - b[0]) ** 2 + (a.y - b[1]) ** 2 + (a.z - b[2]) ** 2) if isinstance(b, (tuple, list)) \
        else math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)


def pathloss_db(d, f_mhz):
    """Log-distance path loss. PL(1 m) = free-space (20log10 f + 32.44 - 60), phir 10*n*log10(d)."""
    pl0 = 20.0 * math.log10(f_mhz) + 32.44 - 60.0
    return pl0 + 10.0 * RF_PATHLOSS_EXP * math.log10(max(d, 1.0))


def db_sum(*dbm):
    return 10.0 * math.log10(sum(10.0 ** (x / 10.0) for x in dbm))


# Tx power: COMMS_RADIUS pe SNR = SNR_MIN + MARGIN
DRONE_TX_DBM = RF_NOISE_FLOOR_DBM + RF_SNR_MIN_DB + RF_LINK_MARGIN_DB + pathloss_db(COMMS_RADIUS, MID_MHZ)

# Jammer power: full-band barrage (power N channels mein split) JAMMER_RADIUS pe reference link ko
# exactly SNR_MIN tak girata hai (=> sphere visual = barrage denial radius). Narrow-band modes ki
# PSD 10*log10(N) dB zyada hoti hai, isliye us ek channel pe unki reach is sphere se badi hoti hai.
_J_AT_EDGE = RF_NOISE_FLOOR_DBM + 10.0 * math.log10(10.0 ** (RF_LINK_MARGIN_DB / 10.0) - 1.0)
JAMMER_TX_DBM = _J_AT_EDGE + pathloss_db(JAMMER_RADIUS, MID_MHZ) + 10.0 * math.log10(len(FREQUENCIES))


class Jammer:
    def __init__(self, position=JAMMER_POSITION, mode=JAMMER_MODE, tx_dbm=JAMMER_TX_DBM):
        self.position = tuple(position)
        self.mode = mode
        self.tx_dbm = tx_dbm
        self.active = False
        self.spot_channel = JAMMER_SPOT_CHANNEL
        self.sweep_dwell = JAMMER_SWEEP_DWELL
        self.follower_delay = JAMMER_FOLLOWER_DELAY

    def jammed_psd_dbm(self, channel, t, hop_channel, t_in_slot):
        """Is waqt `channel` pe jammer ka radiated power (dBm), ya None agar wo channel jam nahi."""
        if not self.active:
            return None
        n = len(FREQUENCIES)
        if self.mode == 'barrage':
            return self.tx_dbm - 10.0 * math.log10(n)
        if self.mode == 'spot':
            return self.tx_dbm if channel == self.spot_channel else None
        if self.mode == 'sweep':
            swept = FREQUENCIES[int(t / self.sweep_dwell) % n]
            return self.tx_dbm if channel == swept else None
        if self.mode == 'follower':
            # reactive: hop detect karke retune karne mein follower_delay lagta hai
            return self.tx_dbm if (channel == hop_channel and t_in_slot >= self.follower_delay) else None
        return None


class SpectrumEnvironment:
    def __init__(self, hop_key=HOP_KEY, jammer=None):
        self.hop_key = hop_key
        self.jammer = jammer if jammer is not None else Jammer()
        self._blacklist = []          # [{'ch', 'effective', 'expires'}]
        self._hop_cache = (None, None, None)    # (slot, banned, channel) — HMAC har link-check pe repeat na ho

    # -- jammer control ------------------------------------------------------
    @property
    def jammer_active(self):
        return self.jammer.active

    @jammer_active.setter
    def jammer_active(self, v):
        self.jammer.active = bool(v)
        if not v:
            self._blacklist.clear()

    # -- FHSS ----------------------------------------------------------------
    def usable_channels(self, t):
        banned = {b['ch'] for b in self._blacklist if b['effective'] <= t < b['expires']}
        ch = [c for c in FREQUENCIES if c not in banned]
        return ch if ch else list(FREQUENCIES)

    @staticmethod
    def slot(t):
        return int(t // HOP_DWELL)

    @staticmethod
    def t_in_slot(t):
        return t - (t // HOP_DWELL) * HOP_DWELL

    def hop_channel(self, t):
        """HMAC-SHA256(key, slot) se pseudo-random channel. Key ke bina sequence unpredictable."""
        slot = self.slot(t)
        banned = tuple(sorted(b['ch'] for b in self._blacklist if b['effective'] <= t < b['expires']))
        c_slot, c_banned, c_ch = self._hop_cache
        if c_slot == slot and c_banned == banned:
            return c_ch
        usable = self.usable_channels(t)
        digest = hmac.new(self.hop_key, struct.pack('>Q', slot), hashlib.sha256).digest()
        ch = usable[int.from_bytes(digest[:4], 'big') % len(usable)]
        self._hop_cache = (slot, banned, ch)
        return ch

    # -- link budget -----------------------------------------------------------
    def jam_dbm_at(self, pos, channel, t):
        """Jammer ka received power (dBm) `pos` pe `channel` par; None => us channel pe jam nahi."""
        psd = self.jammer.jammed_psd_dbm(channel, t, self.hop_channel(t), self.t_in_slot(t))
        if psd is None:
            return None
        return psd - pathloss_db(_dist(pos, self.jammer.position), CHANNEL_MHZ[channel])

    def _sinr(self, signal_dbm, jam_dbm):
        denom = RF_NOISE_FLOOR_DBM if jam_dbm is None else db_sum(RF_NOISE_FLOOR_DBM, jam_dbm)
        return signal_dbm - denom

    def link_sinr_db(self, pos_a, pos_b, t):
        ch = self.hop_channel(t)
        sig = DRONE_TX_DBM - pathloss_db(_dist(pos_a, pos_b), CHANNEL_MHZ[ch])
        ja, jb = self.jam_dbm_at(pos_a, ch, t), self.jam_dbm_at(pos_b, ch, t)
        worst = None if (ja is None and jb is None) else max(x for x in (ja, jb) if x is not None)
        return self._sinr(sig, worst)

    @staticmethod
    def per_from_sinr(sinr_db):
        x = RF_PER_SLOPE * (sinr_db - RF_SNR_MIN_DB)
        if x > 60:
            return 0.0
        if x < -60:
            return 1.0
        return 1.0 / (1.0 + math.exp(x))

    def link_per(self, pos_a, pos_b, t):
        return self.per_from_sinr(self.link_sinr_db(pos_a, pos_b, t))

    def link_up(self, pos_a, pos_b, t):
        return self.link_per(pos_a, pos_b, t) < 0.5

    # -- per-drone signal (reference link at COMMS_RADIUS) --------------------------
    def reference_signal_percent(self, pos, t):
        ch = self.hop_channel(t)
        sig = DRONE_TX_DBM - pathloss_db(COMMS_RADIUS, CHANNEL_MHZ[ch])
        sinr = self._sinr(sig, self.jam_dbm_at(pos, ch, t))
        return max(0.0, min(100.0, (sinr - RF_SNR_MIN_DB) / RF_LINK_MARGIN_DB * 100.0))

    # -- GNSS jamming (L-band, bahut weak signal => comms se badi range) -----------------
    def gnss_jammed_at(self, pos):
        if not self.jammer.active:
            return False
        return _dist(pos, self.jammer.position) < JAMMER_RADIUS * GNSS_JAM_RADIUS_FACTOR

    # -- Adaptive frequency hopping ---------------------------------------------------
    def observe_interference(self, pos, t):
        """Drone apne current hop channel pe RSSI sense karta hai; jam mile to channel ko
        blacklist karne ki report deta hai (AFH_LAG ke baad poore swarm pe effective —
        gossip idealised)."""
        if not AFH_ENABLED or not self.jammer.active:
            return
        ch = self.hop_channel(t)
        j = self.jam_dbm_at(pos, ch, t)
        if j is None or j < RF_NOISE_FLOOR_DBM + INTERFERENCE_DETECT_DB:
            return
        if any(b['ch'] == ch and b['expires'] > t for b in self._blacklist):
            return
        if len(self.usable_channels(t + AFH_LAG)) <= AFH_MIN_CHANNELS:
            return
        self._blacklist.append({'ch': ch, 'effective': t + AFH_LAG, 'expires': t + AFH_LAG + AFH_BLACKLIST_SECONDS})
        self._blacklist = [b for b in self._blacklist if b['expires'] > t]

    def blacklisted(self, t):
        return sorted({b['ch'] for b in self._blacklist if b['effective'] <= t < b['expires']})
