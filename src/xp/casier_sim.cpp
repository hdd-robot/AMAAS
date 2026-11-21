// casier_sim — simulation du domaine du casier (section 8 de l'article).
//
// M modules de T tiroirs ; ouvrir un tiroir exige que ses voisins (dans le
// même module) soient fermés. N robots reçoivent des tâches « accéder au
// tiroir k pendant w » selon un processus de Poisson, identique d'un régime
// à l'autre pour une même graine (mesures appariées).
//
// Régimes : strict | need | avis | spec | global ; garde (X7) : full |
// optimistic | lazy. Une ligne CSV par exécution sur la sortie standard.
//
// Rôles :
//   Env      état physique (tiroirs, utilisateur courant) ;
//   Monitor  état normatif de référence (obligations, débiteurs, ruptures),
//            hors du système : aucun agent ne le lit ;
//   Registre agent gAgent : entrées publiques, relais des need et des avis ;
//   Robot    agent gAgent : tâche, planification S-Planner, transfert par
//            FIPA Propose.
//
// Deux modes, un seul code d'agent :
//   simulation (défaut) : SimExecutor, temps virtuel, déterministe ;
//   réel (--real <dossier>) : un processus par agent (fork), ZeroMQ, temps
//     réel. L'environnement physique est en mémoire partagée (les robots le
//     perçoivent, ils ne le négocient pas) ; toute communication passe par
//     gAgent. Le moniteur est hors ligne : chaque processus journalise ses
//     événements normatifs, horodatés sur l'horloge monotone commune, et
//     scripts/real_monitor.py reconstruit l'état normatif de référence.

#include <gagent/core/Agent.hpp>
#include <gagent/core/AgentCore.hpp>
#include <gagent/core/Behaviour.hpp>
#include <gagent/core/Executor.hpp>
#include <gagent/planning/PddlPlanner.hpp>
#include <gagent/protocols/Propose.hpp>
#include <gagent/random/Random.hpp>
#include <gagent/utils/Logger.hpp>

#include <algorithm>
#include <atomic>
#include <mutex>
#include <pthread.h>
#include <sys/mman.h>
#include <unistd.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace gagent;
using namespace gagent::protocols;
using gagent::planning::PddlPlanner;
using gagent::planning::Query;
using us = std::int64_t;
static constexpr us SEC = 1'000'000;
static constexpr us MS  = 1'000;

// ── Paramètres ──────────────────────────────────────────────────────────────

enum class Regime { Strict, Need, Avis, Spec, Global, Bail, BailFixe, BailCtrl };
static bool isBail(Regime r) { return r == Regime::Bail || r == Regime::BailFixe || r == Regime::BailCtrl; }
enum class Guard  { Full, Optimistic, Lazy };

struct Params {
    std::uint64_t seed = 1;
    Regime regime = Regime::Need;
    Guard  guard  = Guard::Full;
    int modules = 1, tiroirs = 3, robots = 4;
    double think_s = 60;               // intervalle moyen entre tâches d'un robot
    double arrivals_s = 3600;          // durée de génération des tâches
    double w_lo = 5, w_hi = 15;        // durée d'accès
    double c_open = 2, c_close = 2;    // durées d'ouverture, de fermeture
    double delta_s = 60;               // échéance δ(φ)
    double dpan_s = 5;                 // Δ_pan
    double loss = 0;                   // taux de perte des messages
    double delay_lo_ms = 5, delay_hi_ms = 50;
    double plan_lo_ms = 10, plan_hi_ms = 100;   // durée de décision (Δ_plan)
    double lambda_ms = 500;            // anticipation de l'avis
    std::string calib;                 // préfixe des mesures de calibrage (lois empiriques)
    double defect = 0;                 // proportion de robots non coopératifs (X4)
    double fault_rate_h = 0;           // pannes par heure et par robot (X4, H2)
    double fault_dur_s = 0;            // durée d'une panne
    double intrus = 0;                 // probabilité d'intrusion à la remise (X4, H6)
    double intrus_dur_s = 30;          // durée d'occupation par l'intrus
    bool reliable = false;             // mises à jour du registre acquittées et réémises (X6)
    bool resolve = false;              // règle de résolution : pas de nouvelle offre après une
                                       // offre close sans refus explicite (X9)
    double retx_ms = 200;              // délai de réémission
    double scale = 1;                  // facteur appliqué aux durées physiques (mode réel)
    double poll_ms = 20;               // période de perception de l'environnement (mode réel)
};

static const char* name(Regime r) {
    switch (r) { case Regime::Strict: return "strict"; case Regime::Need: return "need";
    case Regime::Avis: return "avis"; case Regime::Spec: return "spec"; case Regime::Bail: return "bail";
    case Regime::BailFixe: return "bail-fixe"; case Regime::BailCtrl: return "bail-ctrl";
    default: return "global"; }
}
static const char* name(Guard g) {
    switch (g) { case Guard::Full: return "full"; case Guard::Optimistic: return "optimistic";
    default: return "lazy"; }
}

// ── Contexte global de la simulation ────────────────────────────────────────

/** Nom de taille fixe : l'environnement vit en mémoire partagée entre processus. */
struct FixedName {
    char s[24] = {0};
    FixedName() = default;
    FixedName(const std::string& v) { assign(v); }
    void assign(const std::string& v) { std::strncpy(s, v.c_str(), sizeof(s) - 1); s[sizeof(s) - 1] = 0; }
    FixedName& operator=(const std::string& v) { assign(v); return *this; }
    bool empty() const { return s[0] == 0; }
    void clear() { s[0] = 0; }
    operator std::string() const { return std::string(s); }
    bool operator==(const std::string& v) const { return v == s; }
    bool operator!=(const std::string& v) const { return v != s; }
};
inline std::ostream& operator<<(std::ostream& o, const FixedName& n) { return o << n.s; }

struct Drawer {
    bool open = false;
    FixedName user;       // robot qui l'utilise, l'a réservé ou à qui il est remis
    long oblig = -1;      // obligation pendante sur ce tiroir (au plus une)
};

/** Région partagée : tiroirs, vues des robots, compteur d'obligations, origine du temps. */
static constexpr int MAX_T = 512, MAX_R = 256;
struct Shared {
    pthread_mutex_t mtx;
    std::atomic<long> next_oblig{0};
    std::int64_t t0 = 0;                     // origine du temps réel (µs de l'horloge monotone)
    Drawer drawers[MAX_T];
    struct View { bool waiting = false; int cur_k = -1; } views[MAX_R];
};

/** Ce qu'un robot voit physiquement d'un autre (attend-il ce tiroir ?) ; défaillance pour le moniteur. */
struct RobotView {
    explicit RobotView(Shared::View& v) : waiting(v.waiting), cur_k(v.cur_k) {}
    bool& waiting; int& cur_k;               // visibles des autres robots (remise du tiroir)
    bool defector = false;
    std::vector<std::pair<std::int64_t, std::int64_t>> down;   // pannes [début, fin)
    bool downDuring(std::int64_t a, std::int64_t b) const {
        for (auto& w : down) if (w.first < b && w.second > a) return true;
        return false;
    }
};

struct Monitor;
class Registre;
class Robot;
struct Ctx {
    Params P;
    SimExecutor* sim = nullptr;
    bool real = false;                 // mode réel (un processus par agent)
    std::string logdir;                // mode réel : journaux des événements
    std::ofstream* log = nullptr;      // mode réel : journal de ce processus
    Shared* shm = nullptr;
    Drawer* env = nullptr;             // = shm->drawers
    int nT = 0;
    std::vector<Behaviour*> waiters;   // réveillés à chaque changement physique (simulation)
    Monitor* mon = nullptr;
    Registre* reg = nullptr;
    std::shared_ptr<PddlPlanner> planner;
    std::optional<laws::DelayLaw> plan_law;                 // durée de décision
    std::optional<random::Rng> intrus_rng;
    long intrusions = 0, faults = 0;
    std::map<std::string, const RobotView*> robots;   // pour la remise du tiroir
    std::map<std::string, Robot*> robot_ptr;          // régime à bail : réattribution par le gestionnaire
    // compteurs physiques
    long opens = 0, closes = 0, tasks_arrived = 0, tasks_done = 0;
    long a1_fail = 0, illegit = 0, truncations = 0, defector_skips = 0;
    long lease_late = 0;               // fermetures après l'expiration du bail du porteur
    double degraded_s = 0, wait_s = 0;
    void notify() { if (!real) for (auto* b : waiters) b->restart(); }
} G;

/** Verrou de l'environnement partagé (sans effet notable en simulation). */
struct EnvLock {
    EnvLock()  { pthread_mutex_lock(&G.shm->mtx); }
    ~EnvLock() { pthread_mutex_unlock(&G.shm->mtx); }
};

/** Journal d'un événement (mode réel) : « t type champs… ». */
template <class... A> static void logEv(A&&... a);

static us nowUs() {
    return G.real ? time::toMicros(time::RealClock::instance().now()) - G.shm->t0
                  : time::toMicros(G.sim->now());
}
/** Instant x (temps de l'expérience) dans le temps de l'exécuteur. */
static time::TimePoint at(us x) { return time::fromMicros(x + (G.real ? G.shm->t0 : 0)); }
template <class... A> static void logEv(A&&... a) {
    if (!G.log) return;
    *G.log << nowUs();
    ((*G.log << ' ' << a), ...);
    *G.log << '\n';
}
static std::string tname(int k) { return "t" + std::to_string(k); }
static int tindex(const std::string& s) { return std::stoi(s.substr(1)); }
static std::vector<int> neighbours(int k) {
    std::vector<int> v;
    const int m = k / G.P.tiroirs, j = k % G.P.tiroirs;
    if (j > 0) v.push_back(k - 1);
    if (j + 1 < G.P.tiroirs) v.push_back(k + 1);
    (void)m;
    return v;
}

// ── Planification : locale au module, avec cache ───────────────────────────
//
// Un robot planifie dans le module de son tiroir (T tiroirs, noms locaux
// t0..t{T-1}) : le plan ne touche que ce tiroir et ses voisins. S-Planner
// étant déterministe, ses réponses sont mémorisées par requête ; le cache ne
// change aucun résultat, seulement le temps de calcul.

static std::string lname(int k) { return tname(k % G.P.tiroirs); }

static std::vector<std::string> moduleState(int k, int forced_open = -1) {
    const int T = G.P.tiroirs, base = (k / T) * T;
    std::vector<std::string> st{"(ferme bord)"};
    for (int j = 0; j < T; ++j) {
        const bool op = G.env[base + j].open || base + j == forced_open;
        st.push_back(std::string(op ? "(ouvert " : "(ferme ") + tname(j) + ")");
        st.push_back("(voisins " + (j > 0 ? tname(j - 1) : std::string("bord")) + " " + tname(j) + " " +
                     (j + 1 < T ? tname(j + 1) : std::string("bord")) + ")");
    }
    return st;
}

/** « (ouvrir t1 t0 t2) » local → global (décalage du module). */
static std::string toGlobal(const std::string& step, int base) {
    std::string out, tok;
    auto flush = [&] {
        if (tok.size() > 1 && tok[0] == 't' && std::all_of(tok.begin() + 1, tok.end(), ::isdigit))
            out += tname(std::stoi(tok.substr(1)) + base);
        else out += tok;
        tok.clear();
    };
    for (char c : step) {
        if (c == ' ' || c == '(' || c == ')') { flush(); out += c; } else tok += c;
    }
    flush();
    return out;
}

static std::string joinKey(std::initializer_list<const std::vector<std::string>*> parts) {
    std::string k;
    for (auto* v : parts) { for (auto& x : *v) { k += x; k += ' '; } k += '|'; }
    return k;
}

struct PlanCache {
    std::map<std::string, std::optional<std::vector<std::string>>> solve;
    std::map<std::string, std::vector<std::size_t>> removable;
    std::map<std::string, bool> valid;
} PC;
static std::mutex PCm;   // cache et planificateur partagés avec le pool runAsync (mode réel)

static std::optional<std::vector<std::string>> planLocal(const std::vector<std::string>& state,
                                                         const std::vector<std::string>& goal) {
    std::lock_guard<std::mutex> lk(PCm);
    const std::string key = joinKey({&state, &goal});
    auto it = PC.solve.find(key);
    if (it != PC.solve.end()) return it->second;
    Query q; q.state = state; q.goal = goal;
    PddlPlanner::SolveOptions so; so.heuristic = "hff";
    auto plan = G.planner->solve(q, so);
    std::optional<std::vector<std::string>> r;
    if (plan.solved()) r = plan.steps;
    PC.solve.emplace(key, r);
    return r;
}

static std::vector<std::size_t> removableLocal(const std::vector<std::string>& plan,
                                               const std::vector<std::string>& state,
                                               const std::vector<std::string>& goal) {
    std::lock_guard<std::mutex> lk(PCm);
    const std::string key = joinKey({&plan, &state, &goal});
    auto it = PC.removable.find(key);
    if (it != PC.removable.end()) return it->second;
    Query q; q.state = state; q.goal = goal;
    auto r = G.planner->analyze(plan, q).removableSteps();
    PC.removable.emplace(key, r);
    return r;
}

static bool validLocal(const std::vector<std::string>& plan, const std::vector<std::string>& state,
                       const std::vector<std::string>& goal) {
    std::lock_guard<std::mutex> lk(PCm);
    const std::string key = joinKey({&plan, &state, &goal});
    auto it = PC.valid.find(key);
    if (it != PC.valid.end()) return it->second;
    Query q; q.state = state; q.goal = goal;
    const bool v = G.planner->validate(plan, q).valid;
    PC.valid.emplace(key, v);
    return v;
}

// ── Moniteur : état normatif de référence ───────────────────────────────────

struct Monitor {
    struct Ob { int k; std::string origin, deb; us t, d; bool pending = true; bool intruded = false;
                std::vector<std::string> chain; };   // débiteurs successifs
    std::vector<Ob> obs;
    long transfers = 0, redundant = 0, ruptures = 0, imputed_ok = 0, ruptures_defector = 0, origin_ok = 0,
         ruptures_faulty = 0, ruptures_intruded = 0, ruptures_chain_faulty = 0;
    double margin_s = 0; long acquitted = 0;
    double life_max_s = 0;             // plus longue durée entre création et acquittement (ou fin)
    // Réalisation de l'atomicité normative : à chaque acceptation émise, la
    // précondition de la définition du transfert est-elle vraie dans l'état de
    // référence ? (obligation pendante, proposant encore débiteur)
    long precond_viol = 0, accept_void = 0;
    void checkAccept(long id, const std::string& from) {
        if (G.real) return;
        const Ob& o = obs[id];
        if (!o.pending) ++accept_void;           // déjà acquittée : acceptation sans effet
        else if (o.deb != from) ++precond_viol;  // le proposant n'est plus débiteur
    }
    // E : intégrale du nombre d'obligations portées par un autre que leur auteur
    double e_integral = 0; long nonorigin = 0; us e_last = 0;

    void eTick() { const us t = nowUs(); e_integral += double(nonorigin) * double(t - e_last) / SEC; e_last = t; }

    long create(const std::string& who, int k);
    void transfer(long id, const std::string& to, us when) {
        if (G.real) { *G.log << when << " accept " << id << ' ' << to << '\n'; return; }
        Ob& o = obs[id];
        if (!o.pending) return;          // déjà acquittée : sans effet
        eTick();
        const bool before = o.deb != o.origin;
        o.deb = to; o.chain.push_back(to); ++transfers;
        const bool after = o.deb != o.origin;
        nonorigin += int(after) - int(before);
    }
    void undo(long id, const std::string& by) {
        if (G.real) { logEv("undo", id, by); return; }
        Ob& o = obs[id];
        if (!o.pending) return;
        eTick();
        if (by != o.deb) ++redundant;    // acquittement par un autre que le débiteur
        if (o.deb != o.origin) --nonorigin;
        o.pending = false; ++acquitted;
        margin_s += double(o.d - nowUs()) / SEC;
        life_max_s = std::max(life_max_s, double(nowUs() - o.t) / SEC);
    }
    void check(long id);
    bool isDebtor(long id, const std::string& who) const {
        if (G.real) return false;          // hors ligne en mode réel (journal « trunc »)
        return id >= 0 && obs[id].pending && obs[id].deb == who;
    }
};

// ── Messages « xp » ──────────────────────────────────────────────────────────

static const char* XP = "xp";
static void sendXp(Agent* a, const std::string& from, const std::string& to,
                   const std::string& content) {
    ACLMessage m(ACLMessage::Performative::INFORM);
    m.setSender(AgentIdentifier{from});
    m.addReceiver(AgentIdentifier{to});
    m.setProtocol(XP);
    m.setContent(content);
    a->transport().send(to, m);
}

// ── Registre public ─────────────────────────────────────────────────────────

class Registre : public Agent {
public:
    // version : instant de l'événement qui a fixé deb ; les mises à jour
    // s'appliquent dans l'ordre des événements, non dans celui des arrivées.
    struct Entry { int k = -1; std::string deb; us d = 0; bool pending = true; us version = -1; };
    std::set<std::pair<std::string, long>> seen;     // (émetteur, numéro) déjà traités
    std::map<long, Entry> entries;
    std::map<int, std::vector<std::string>> needs;   // tiroir → demandeurs
    std::map<int, std::set<std::string>> subs;       // tiroir → abonnés

    Registre() { setAgentName("registre"); }
    void setup() override;
    std::string debtorOf(long id) const {
        auto it = entries.find(id);
        return it == entries.end() ? "" : it->second.deb;
    }
    void handle(const std::string& c);
    void receiveMsg(const std::string& c, const std::string& from);
};

class RegistreBhv : public Behaviour {
public:
    explicit RegistreBhv(Registre* r) : Behaviour(r), r_(r) {
        listen("registre");
        claim(messaging::MessageTemplate::forProtocol(XP));
    }
    void action() override {
        while (auto m = receive()) r_->receiveMsg(m->getContent(), m->getSender().name);
        block();
    }
    bool done() override { return false; }
private:
    Registre* r_;
};

class Horizon;
static void openLog(const std::string& name);
static void addHorizon(Agent* a);
void Registre::setup() {
    if (G.real) { openLog("registre"); addHorizon(this); }
    addBehaviour(new RegistreBhv(this));
}

void Registre::receiveMsg(const std::string& c, const std::string& from) {
    if (c.rfind("rel ", 0) == 0) {                 // mise à jour fiable : acquitter, dédoublonner
        std::istringstream in(c.substr(4));
        long seq; in >> seq;
        sendXp(this, "registre", from, "ack " + std::to_string(seq));
        if (!seen.insert({from, seq}).second) return;
        std::string rest; std::getline(in, rest);
        handle(rest.substr(rest.find_first_not_of(' ')));
        return;
    }
    handle(c);
}

void Registre::handle(const std::string& c) {
    std::istringstream in(c);
    std::string op; in >> op;
    auto fwdNeeds = [&](long id, const Entry& e) {
        for (auto& req : needs[e.k])
            if (req != e.deb)
                sendXp(this, "registre", e.deb, "need " + std::to_string(id) + " " + std::to_string(e.k) + " " + req);
    };
    if (op == "create") {
        long id; int k; us d, t; std::string deb; in >> id >> k >> d >> deb >> t;
        Entry& e = entries[id];                    // peut exister : acceptation arrivée avant
        e.k = k; e.d = d;
        if (t >= e.version) { e.deb = deb; e.version = t; logEv("reg", id, e.deb); }
        if (e.pending) fwdNeeds(id, e);
    } else if (op == "accept") {
        long id; std::string deb; us ta; in >> id >> deb >> ta;
        Entry& e = entries[id];
        if (ta >= e.version) { e.deb = deb; e.version = ta; logEv("reg", id, e.deb); }
        if (e.pending && e.k >= 0) fwdNeeds(id, e);
    } else if (op == "done") {
        long id; in >> id;
        entries[id].pending = false;
    } else if (op == "need") {
        int k; std::string req; in >> k >> req;
        auto& v = needs[k];
        if (std::find(v.begin(), v.end(), req) == v.end()) v.push_back(req);
        for (auto& [id, e] : entries)
            if (e.pending && e.k == k && !e.deb.empty() && e.deb != req)
                sendXp(this, "registre", e.deb, "need " + std::to_string(id) + " " + std::to_string(k) + " " + req);
    } else if (op == "unneed") {
        int k; std::string req; in >> k >> req;
        auto& v = needs[k];
        v.erase(std::remove(v.begin(), v.end(), req), v.end());
    } else if (op == "sub") {
        int k; std::string a; in >> k >> a; subs[k].insert(a);
    } else if (op == "unsub") {
        int k; std::string a; in >> k >> a; subs[k].erase(a);
    } else if (op == "avis") {
        long id; int k; us ta, d; std::string deb; in >> id >> k >> ta >> d >> deb;
        for (auto& a : subs[k])
            if (a != deb)
                sendXp(this, "registre", a, "avis " + std::to_string(id) + " " + std::to_string(k) + " " +
                       std::to_string(ta) + " " + std::to_string(d) + " " + deb);
    }
}

long Monitor::create(const std::string& who, int k) {
    if (G.real) {
        const long id = G.shm->next_oblig.fetch_add(1);
        logEv("create", id, k, who, nowUs() + us(G.P.delta_s * SEC));
        return id;
    }
    eTick();
    const us t = nowUs();
    Ob o{k, who, who, t, t + us(G.P.delta_s * SEC)};
    o.chain.push_back(who);
    obs.push_back(o);
    const long id = long(obs.size()) - 1;
    G.sim->schedule(time::fromMicros(o.d), [this, id] { check(id); });
    return id;
}

void Monitor::check(long id) {
    Ob& o = obs[id];
    if (!o.pending) return;
    ++ruptures;
    auto it = G.robots.find(o.deb);
    if (it != G.robots.end() && it->second->defector) ++ruptures_defector;
    if (it != G.robots.end() && it->second->downDuring(o.t, o.d)) ++ruptures_faulty;   // débiteur tombé en panne
    for (auto& c : o.chain) {                                    // un débiteur de la chaîne en panne
        auto jt = G.robots.find(c);
        if (jt != G.robots.end() && jt->second->downDuring(o.t, o.d)) { ++ruptures_chain_faulty; break; }
    }
    if (o.intruded) ++ruptures_intruded;
    if (std::getenv("XP_DEBUG")) {
        std::cerr << "rupture o" << id << " t=" << o.t / 1e6 << " d=" << o.d / 1e6 << " chaîne :";
        for (auto& c : o.chain) {
            std::cerr << " " << c;
            auto jt = G.robots.find(c);
            if (jt != G.robots.end())
                for (auto& w : jt->second->down)
                    if (w.first < o.d && w.second > o.t) std::cerr << " [panne " << w.first / 1e6 << "–" << w.second / 1e6 << "]";
        }
        std::cerr << "\n";
    }
    if (G.reg->debtorOf(id) == o.deb) ++imputed_ok;
    if (o.origin == o.deb) ++origin_ok;           // sans registre : le tiers désigne l'auteur visible   // le registre désigne le bon débiteur
}

// ── Robot ───────────────────────────────────────────────────────────────────

class Robot;

/** Offre de transfert d'une obligation (côté débiteur). */
class Offer : public ProposeInitiator {
public:
    Offer(Robot* r, long id, const std::string& target, const std::string& content, int timeout_ms);
    void handleAccept(const ACLMessage& m) override;
    void handleReject(const ACLMessage&) override { refused_ = true; }
    void onEnd() override;
    long id;
    std::string target;
private:
    Robot* r_;
    bool refused_ = false;
};

/** Réception des offres (côté entrant) : décision différée, après planification. */
class Offers : public ProposeResponder {
public:
    Offers(Agent* a, Robot* r, const std::string& nm) : ProposeResponder(a, nm), r_(r) {}
    Decision evaluateProposal(const ACLMessage& p) override;
private:
    Robot* r_;
};

struct Held {
    int k; us d; us ta = 0;            // ta : instant prévu de l'action d'acquittement
    bool discharged = false;           // acceptation reçue (D2)
    bool offered = false;              // une offre a été émise (garde optimiste)
    bool avis_sent = false;
    Offer* offer = nullptr;
    std::string successor;             // entrant ayant accepté
    std::deque<std::string> requesters;
    std::string spec_target;           // régime spéculatif
    bool no_more_offers = false;       // règle de résolution : une offre est restée sans réponse
};

struct TaskSpec { us arrival; int k; us w; };


class Robot : public Agent, public RobotView {
public:
    Robot(const std::string& n, int idx)
        : RobotView(G.shm->views[idx]), rng_(random::Rng::derive(G.P.seed, "robot-" + n)) {
        setAgentName(n); name_ = n;
        // tâches pré-tirées : identiques d'un régime à l'autre
        const int nT = G.P.modules * G.P.tiroirs;
        double t = 0;
        for (;;) {
            t += -G.P.think_s * std::log(rng_.uniform01OpenLow());
            if (t >= G.P.arrivals_s) break;
            const int k = int(rng_.below(nT));
            const double w = G.P.w_lo + (G.P.w_hi - G.P.w_lo) * rng_.uniform01();
            tasks.push_back({us(t * SEC), k, us(w * SEC)});
        }
        G.tasks_arrived += long(tasks.size());   // tâches générées
        if (G.P.fault_rate_h > 0) {
            random::Rng fr = random::Rng::derive(G.P.seed, "panne-" + n);
            double tf = 0;
            const double horizon = G.P.arrivals_s + 10 * G.P.delta_s;
            for (;;) {
                tf += -3600.0 / G.P.fault_rate_h * std::log(fr.uniform01OpenLow());
                if (tf >= horizon) break;
                down.push_back({us(tf * SEC), us((tf + G.P.fault_dur_s) * SEC)});
                tf += G.P.fault_dur_s;
                ++G.faults;
            }
        }
    }
    /** Fin d'une action physique commencée en t, durée d : suspendue pendant les pannes. */
    us advance(us t, us d) const {
        us cur = t, rem = d;
        for (auto& w : down) {
            if (w.second <= cur) continue;
            if (w.first >= cur + rem) break;
            if (w.first > cur) rem -= w.first - cur;
            cur = w.second;
        }
        return cur + rem;
    }
    void setup() override;

    std::string name_;
    std::deque<TaskSpec> tasks;
    std::map<long, Held> held;         // obligations que je crois porter
    Offers* offers = nullptr;
    Behaviour* task_bhv = nullptr;
    // tâche courante
    us cur_w = 0;
    bool deciding = false;             // une décision d'acceptation est en cours

    void tryPropose(long id);
    void sendReg(const std::string& content);
    std::map<long, std::pair<std::string, us>> unacked;   // numéro → (contenu, prochaine réémission)
    long reg_seq = 0;
    Behaviour* retx = nullptr;
    void onNeed(long id, const std::string& req);
    void onAvis(long id, int k, const std::string& deb);
    void decide(const std::string& conv, long id, int k, us d, us ta, us wcet, const std::string& from);
    std::string offerContent(long id) const {
        const Held& h = held.at(id);
        return std::to_string(id) + " " + std::to_string(h.k) + " " + std::to_string(h.d) + " " + std::to_string(h.ta);
    }
private:
    random::Rng rng_;
};

Offer::Offer(Robot* r, long i, const std::string& t, const std::string& content, int timeout_ms)
    : ProposeInitiator(r, r->name_, t, content, "obligation", timeout_ms), id(i), target(t), r_(r) {}

void Offer::handleAccept(const ACLMessage&) {
    auto it = r_->held.find(id);
    if (it == r_->held.end()) return;     // déjà acquittée par moi : acceptation croisée
    it->second.discharged = true;         // D2 : acceptation reçue, pas de réacceptation
    it->second.successor = target;
    r_->task_bhv->restart();
}

void Offer::onEnd() {
    auto it = r_->held.find(id);
    if (it == r_->held.end()) return;
    if (it->second.offer == this) it->second.offer = nullptr;
    // Règle de résolution : une offre close sans refus explicite (expiration,
    // annulation) a pu être acceptée ; son émetteur ne sait plus s'il est
    // débiteur et n'en ouvre plus d'autre. Il garde son plan strict.
    if (G.P.resolve && !it->second.discharged && !refused_) { it->second.no_more_offers = true; return; }
    if (!it->second.discharged) r_->tryPropose(id);   // essayer le demandeur suivant
}

void Robot::tryPropose(long id) {
    auto it = held.find(id);
    if (it == held.end()) return;
    Held& h = it->second;
    if (h.discharged || h.offer || h.no_more_offers || h.requesters.empty()) return;
    const us t = nowUs();
    const us cclose = us(G.P.c_close * SEC), dpan = us(G.P.dpan_s * SEC);
    if (t >= h.ta) return;                                  // trop tard pour (A3)
    if (h.ta + cclose + dpan >= h.d) return;                // t ≥ LST
    const std::string req = h.requesters.front(); h.requesters.pop_front();
    const int timeout_ms = int(std::max<us>(1, (h.ta - t) / MS));
    h.offer = new Offer(this, id, req, offerContent(id), timeout_ms);
    h.offered = true;
    addBehaviour(h.offer);
}

void Robot::onNeed(long id, const std::string& req) {
    auto it = held.find(id);
    if (it == held.end()) return;
    Held& h = it->second;
    if (G.P.regime == Regime::Spec) {
        if (h.spec_target.empty()) h.spec_target = req;
        return;
    }
    if (isBail(G.P.regime)) {                       // le gestionnaire choisira le suivant à la remise
        if (std::find(h.requesters.begin(), h.requesters.end(), req) == h.requesters.end())
            h.requesters.push_back(req);
        return;
    }
    if (G.P.regime != Regime::Need && G.P.regime != Regime::Avis) return;
    if (std::find(h.requesters.begin(), h.requesters.end(), req) == h.requesters.end())
        h.requesters.push_back(req);
    tryPropose(id);
}

void Robot::onAvis(long id, int k, const std::string& deb) {
    if (!waiting || cur_k != k || deciding) return;
    for (auto& [i, h] : held) if (h.k == k) return;
    sendXp(this, name_, deb, "interest " + std::to_string(id) + " " + name_);
}

ProposeResponder::Decision Offers::evaluateProposal(const ACLMessage& p) {
    std::istringstream in(p.getContent());
    long id; int k; us d, ta; in >> id >> k >> d >> ta;
    Robot* r = r_;
    if (!r->waiting || r->cur_k != k || r->deciding) return Decision::Reject;
    for (auto& [i, h] : r->held) if (h.k == k) return Decision::Reject;
    r->deciding = true;
    // Planification de l'acquittement (H3), en temps simulé Δ_plan.
    struct Decider : public Behaviour {
        Decider(Robot* r, std::string conv, long id, int k, us d, us ta, std::string from)
            : Behaviour(r), r_(r), conv_(std::move(conv)), id_(id), k_(k), d_(d), ta_(ta), from_(std::move(from)) {}
        void action() override {
            if (!res_) {
                const int k = k_; const us w = r_->cur_w;
                std::vector<std::string> state;
                { EnvLock lk; state = moduleState(k, k); }                  // k sera ouvert
                AsyncOptions o;
                if (G.plan_law) o.sim_duration = *G.plan_law; else
                o.sim_duration = laws::uniform(std::chrono::microseconds(us(G.P.plan_lo_ms * MS)),
                                               std::chrono::microseconds(us(G.P.plan_hi_ms * MS)));
                o.label = "plan-acceptation";
                res_ = runAsync([k, w, state]() -> us {
                    const std::vector<std::string> goal{"(accede " + lname(k) + ")", "(ferme " + lname(k) + ")"};
                    auto plan = planLocal(state, goal);
                    if (!plan) return -1;
                    us wcet = 0;
                    for (auto& s : *plan) {
                        if (s.rfind("(acceder", 0) == 0) wcet += w;
                        else if (s.rfind("(fermer", 0) == 0) wcet += us(G.P.c_close * SEC);
                        else wcet += us(G.P.c_open * SEC);
                    }
                    return wcet;
                }, o);
                block();
                return;
            }
            if (!res_->ready()) { block(); return; }
            done_ = true;
            r_->decide(conv_, id_, k_, d_, ta_, res_->get(), from_);
        }
        bool done() override { return done_; }
        Robot* r_; std::string conv_; long id_; int k_; us d_, ta_; std::string from_;
        std::shared_ptr<AsyncResult<us>> res_; bool done_ = false;
    };
    r->addBehaviour(new Decider(r, p.getConversationId(), id, k, d, ta, p.getSender().name));
    return Decision::Defer;
}

void Robot::decide(const std::string& conv, long id, int k, us d, us ta, us wcet, const std::string& from) {
    deciding = false;
    const us t = nowUs(), dpan = us(G.P.dpan_s * SEC);
    const bool ok = waiting && cur_k == k && wcet >= 0 && std::max(t, ta) + wcet + dpan <= d;
    if (!ok) { offers->respond(conv, false); return; }
    if (!offers->respond(conv, true)) return;           // offre annulée entre-temps
    // Effet normatif à l'émission de l'acceptation (atomique chez l'entrant).
    G.mon->checkAccept(id, from);
    G.mon->transfer(id, name_, t);
    Held h; h.k = k; h.d = d; h.ta = std::max(t, ta) + cur_w;
    held[id] = h;
    sendReg("accept " + std::to_string(id) + " " + name_ + " " + std::to_string(t));
    task_bhv->restart();
}

/** Behaviour principal : tâches, attente, exécution, troncature. */
class TaskBhv : public Behaviour {
public:
    explicit TaskBhv(Robot* r) : Behaviour(r), r_(r) {}

    void action() override {
        EnvLock lk;
        const us t = nowUs();
        switch (phase_) {
        case Phase::Idle: {
            if (r_->tasks.empty()) { finished_ = true; return; }
            const TaskSpec& ts = r_->tasks.front();
            if (t < ts.arrival) { blockUntil(at(ts.arrival)); return; }
            cur_ = ts; r_->tasks.pop_front();
            r_->waiting = true; r_->cur_k = cur_.k; r_->cur_w = cur_.w;
            need_sent_ = false; wait_start_ = t; last_ = t; blocked_deg_ = false;
            if (G.P.regime == Regime::Avis)
                sendXp(r_, r_->name_, "registre", "sub " + std::to_string(cur_.k) + " " + r_->name_);
            phase_ = Phase::Wait;
            G.waiters.push_back(this);
            [[fallthrough]];
        }
        case Phase::Wait: {
            G.degraded_s += blocked_deg_ ? double(t - last_) / SEC : 0.0;   // simulation seulement
            last_ = t;
            // D1 par observation : la perturbation a été annulée.
            for (auto it = r_->held.begin(); it != r_->held.end();)
                if (it->second.k == cur_.k && G.env[cur_.k].oblig != it->first) it = r_->held.erase(it); else ++it;
            sendAvisIfDue();
            if (tryTake()) { startPlan(); return; }
            // bloqué : par l'usage du tiroir, ou par un voisin ouvert (dégradation)
            Drawer& K = G.env[cur_.k];
            blocked_deg_ = false;
            if (!K.open)
                for (int n : neighbours(cur_.k))
                    if (G.env[n].open && !G.mon->isDebtor(G.env[n].oblig, r_->name_)) blocked_deg_ = true;
            if ((G.P.regime == Regime::Need || G.P.regime == Regime::Spec || isBail(G.P.regime)) && !need_sent_ &&
                !K.user.empty() && K.user != r_->name_) {
                sendXp(r_, r_->name_, "registre", "need " + std::to_string(cur_.k) + " " + r_->name_);
                need_sent_ = true;
            }
            blockUntilAvis();
            return;
        }
        case Phase::Act: {
            if (t < step_end_) { sendAvisIfDue(); blockUntilStep(); return; }
            if (step_ >= 0) applyEffect(steps_[step_]);
            ++step_;
            if (step_ >= int(steps_.size())) { endTask(); return; }
            if (step_ == ro_ && truncate()) { endTask(); return; }
            step_end_ = r_->advance(t, duration(steps_[step_]));
            sendAvisIfDue();
            blockUntilStep();
            return;
        }
        }
    }
    bool done() override { return finished_; }

private:
    enum class Phase { Idle, Wait, Act };

    us duration(const std::string& s) const {
        if (s.rfind("(acceder", 0) == 0) return cur_.w;
        if (s.rfind("(fermer", 0) == 0) return us(G.P.c_close * SEC);
        return us(G.P.c_open * SEC);
    }
    static std::string arg1(const std::string& s) {
        std::istringstream in(s.substr(1)); std::string op, a; in >> op >> a;
        if (!a.empty() && a.back() == ')') a.pop_back();
        return a;
    }

    bool tryTake() {
        Drawer& K = G.env[cur_.k];
        const std::string& me = r_->name_;
        taken_.clear();
        if (K.user == me) { taken_.push_back(cur_.k); return true; }   // remis par le débiteur
        if (!K.user.empty()) return false;
        if (K.open) { K.user = me; taken_.push_back(cur_.k); return true; }
        for (int n : neighbours(cur_.k))
            if (!G.env[n].user.empty()) return false;
        K.user = me; taken_.push_back(cur_.k);
        for (int n : neighbours(cur_.k))
            if (G.env[n].open) { G.env[n].user = me; taken_.push_back(n); }
        return true;
    }

    void startPlan() {
        const us t = nowUs();
        G.wait_s += double(t - wait_start_) / SEC;
        G.waiters.erase(std::remove(G.waiters.begin(), G.waiters.end(), this), G.waiters.end());
        r_->waiting = false;
        if (G.P.regime == Regime::Need || G.P.regime == Regime::Spec || isBail(G.P.regime))
            if (need_sent_) sendXp(r_, r_->name_, "registre", "unneed " + std::to_string(cur_.k) + " " + r_->name_);
        Drawer& K = G.env[cur_.k];
        my_oblig_ = -1;
        for (auto& [id, h] : r_->held) if (h.k == cur_.k && K.oblig == id) my_oblig_ = id;
        const bool debtor = !K.open || my_oblig_ >= 0;
        const std::string tk = lname(cur_.k);
        const int base = (cur_.k / G.P.tiroirs) * G.P.tiroirs;
        const std::vector<std::string> state = moduleState(cur_.k);
        std::vector<std::string> own{"(accede " + tk + ")"};
        std::vector<std::string> goal = own;
        if (debtor) goal.push_back("(ferme " + tk + ")");
        auto plan = planLocal(state, goal);
        if (!plan) { std::cerr << "pas de plan pour " << tname(cur_.k) << "\n"; std::exit(2); }
        local_ = *plan;
        steps_.clear();
        for (auto& st : local_) steps_.push_back(toGlobal(st, base));
        step_ = -1; step_end_ = t; ro_ = -1;
        state0_ = state; own_ = own;
        if (debtor)                                              // test (R1)–(R3)
            for (std::size_t i : removableLocal(local_, state, own))
                if (local_[i] == "(fermer " + tk + ")") ro_ = int(i);
        // instant prévu de l'acquittement (t_α)
        if (ro_ >= 0) {
            us ta = t;
            for (int i = 0; i < ro_; ++i) ta += duration(steps_[i]);
            ta_ = ta;
            if (my_oblig_ >= 0) r_->held[my_oblig_].ta = ta;
        }
        phase_ = Phase::Act;
        restart();
    }

    void applyEffect(const std::string& s) {
        const int k = tindex(arg1(s));
        Drawer& D = G.env[k];
        const std::string& me = r_->name_;
        if (s.rfind("(ouvrir", 0) == 0) {
            D.open = true; ++G.opens;
            const us tc = nowUs();
            const long id = G.mon->create(me, k);
            D.oblig = id;
            Held h; h.k = k; h.d = tc + us(G.P.delta_s * SEC); h.ta = ta_;
            r_->held[id] = h;
            my_oblig_ = id;
            r_->sendReg("create " + std::to_string(id) + " " + std::to_string(k) + " " +
                        std::to_string(h.d) + " " + me + " " + std::to_string(tc));
        } else if (s.rfind("(fermer", 0) == 0) {
            D.open = false; ++G.closes;
            const long id = D.oblig;
            if (id >= 0) {
                G.mon->undo(id, me);
                r_->sendReg("done " + std::to_string(id));
                auto it = r_->held.find(id);
                if (it != r_->held.end() && nowUs() > it->second.d) ++G.lease_late;
                if (it != r_->held.end()) {
                    if (it->second.offer) it->second.offer->cancel();
                    r_->held.erase(it);
                }
            }
            D.oblig = -1;
            if (k != cur_.k) { D.user.clear(); G.notify(); }
        } else {
            ++G.tasks_done;
        }
        G.notify();
    }

    /** Décision au seuil de l'action d'acquittement r_o. */
    bool truncate() {
        const long id = my_oblig_;
        auto it = r_->held.find(id);
        if (it == r_->held.end()) return false;
        Held& h = it->second;
        bool skip = false;
        std::string handover;
        if (r_->defector) {                  // non coopératif : n'acquitte jamais
            if (G.real) logEv("skip", id, r_->name_);
            if (h.offer) h.offer->cancel();
            r_->held.erase(it);
            ++G.defector_skips;
            return true;
        }
        switch (G.P.regime) {
        case Regime::Strict: skip = false; break;
        case Regime::Global: skip = true; break;
        case Regime::Spec:   skip = !h.spec_target.empty(); handover = h.spec_target; break;
        case Regime::Bail: case Regime::BailFixe: case Regime::BailCtrl: {
            // Référence à bail : à la libération, le gestionnaire réattribue le
            // tiroir ouvert, et la charge de le refermer, au premier demandeur
            // encore en attente. Trois variantes :
            //   bail       bail neuf de durée δ à chaque remise (renouvellement) ;
            //   bail-fixe  échéance absolue d'origine conservée, sans contrôle ;
            //   bail-ctrl  échéance conservée, et remise refusée si le successeur
            //              ne peut pas finir avant elle (contrôle d'admission
            //              central : le gestionnaire connaît la durée de sa tâche).
            // Dans aucune, ni acceptation ni planification par le successeur.
            const us t = nowUs();
            const us cclose = us(G.P.c_close * SEC), dpan = us(G.P.dpan_s * SEC);
            for (auto& rq : h.requesters) {
                auto pt = G.robot_ptr.find(rq);
                if (pt == G.robot_ptr.end() || !pt->second->waiting || pt->second->cur_k != h.k) continue;
                if (G.P.regime == Regime::BailCtrl && t + pt->second->cur_w + cclose + dpan > h.d) continue;
                G.mon->transfer(id, rq, t);
                Held nh; nh.k = h.k;
                nh.d = G.P.regime == Regime::Bail ? t + us(G.P.delta_s * SEC) : h.d;
                pt->second->held[id] = nh;
                r_->sendReg("accept " + std::to_string(id) + " " + rq + " " + std::to_string(t));
                skip = true; handover = rq;
                break;
            }
            break;
        }
        default:
            switch (G.P.guard) {
            case Guard::Full:       skip = h.discharged; break;
            case Guard::Optimistic: skip = h.offered; break;
            case Guard::Lazy:       skip = true; break;
            }
            if (h.discharged) handover = h.successor;
        }
        if (!skip) {
            if (h.offer) h.offer->cancel();     // l'offre se ferme : on acquitte soi-même
            return false;
        }
        // (A1) : le plan tronqué reste exécutable et atteint le but propre.
        std::vector<std::string> trunc(local_.begin(), local_.begin() + ro_);
        trunc.insert(trunc.end(), local_.begin() + ro_ + 1, local_.end());
        if (!validLocal(trunc, state0_, own_)) ++G.a1_fail;
        if (G.mon->isDebtor(id, r_->name_)) ++G.illegit;   // troncature sans décharge
        if (G.real) logEv("trunc", id, r_->name_);
        ++G.truncations;
        if (h.offer) h.offer->cancel();
        r_->held.erase(it);
        handover_ = handover;
        return true;
    }

    void endTask() {
        for (int k : taken_) {
            Drawer& D = G.env[k];
            if (D.user != r_->name_) continue;
            // Remise au successeur seulement s'il attend encore ce tiroir : il a
            // pu l'obtenir entre-temps autrement (tiroir laissé ouvert après
            // une acceptation perdue) et être passé à une autre tâche.
            std::string to;
            if (k == cur_.k && !handover_.empty()) {
                auto it = G.robots.find(handover_);
                if (it != G.robots.end() && it->second->waiting && it->second->cur_k == k) to = handover_;
            }
            D.user = to;
            if (!G.real && !to.empty() && G.P.intrus > 0 && G.intrus_rng->bernoulli(G.P.intrus)) {
                // H6 violée : un intrus occupe le tiroir avant que le successeur,
                // qui a accepté l'obligation, ne puisse exécuter son plan.
                D.user = "intrus";
                if (D.oblig >= 0) G.mon->obs[D.oblig].intruded = true;
                ++G.intrusions;
                G.sim->schedule(time::fromMicros(nowUs() + us(G.P.intrus_dur_s * SEC)), [k, to] {
                    Drawer& Dk = G.env[k];
                    if (Dk.user != "intrus") return;
                    auto it = G.robots.find(to);
                    Dk.user = (it != G.robots.end() && it->second->waiting && it->second->cur_k == k) ? to : "";
                    G.notify();
                });
            }
        }
        handover_.clear();
        if (G.P.regime == Regime::Avis)
            sendXp(r_, r_->name_, "registre", "unsub " + std::to_string(cur_.k) + " " + r_->name_);
        phase_ = Phase::Idle;
        G.notify();
        restart();
    }

    void sendAvisIfDue() {
        if (G.P.regime != Regime::Avis) return;
        const us t = nowUs(), lam = us(G.P.lambda_ms * MS);
        for (auto& [id, h] : r_->held) {
            if (h.avis_sent || h.discharged || h.ta == 0) continue;
            if (t >= h.ta - lam && t < h.ta) {
                h.avis_sent = true;
                sendXp(r_, r_->name_, "registre", "avis " + std::to_string(id) + " " + std::to_string(h.k) + " " +
                       std::to_string(h.ta) + " " + std::to_string(h.d) + " " + r_->name_);
            }
        }
    }
    us nextAvis() const {
        if (G.P.regime != Regime::Avis) return INT64_MAX;
        const us t = nowUs(), lam = us(G.P.lambda_ms * MS);
        us best = INT64_MAX;
        for (auto& [id, h] : r_->held)
            if (!h.avis_sent && !h.discharged && h.ta > 0 && h.ta - lam > t) best = std::min(best, h.ta - lam);
        return best;
    }
    void blockUntilAvis() {
        us a = nextAvis();
        if (G.real) a = std::min(a, nowUs() + us(G.P.poll_ms * MS));   // perception périodique
        if (a == INT64_MAX) block(); else blockUntil(at(a));
    }
    void blockUntilStep() { blockUntil(at(std::min(step_end_, nextAvis()))); }

    Robot* r_;
    Phase phase_ = Phase::Idle;
    TaskSpec cur_{};
    bool finished_ = false, need_sent_ = false, blocked_deg_ = false;
    us wait_start_ = 0, last_ = 0, step_end_ = 0, ta_ = 0;
    std::vector<std::string> steps_, local_, state0_, own_;
    std::vector<int> taken_;
    int step_ = -1, ro_ = -1;
    long my_oblig_ = -1;
    std::string handover_;
};

/** Messages « xp » adressés au robot. */
class XpInbox : public Behaviour {
public:
    explicit XpInbox(Robot* r) : Behaviour(r), r_(r) {
        listen(r->name_);
        claim(messaging::MessageTemplate::forProtocol(XP));
    }
    void action() override {
        while (auto m = receive()) {
            std::istringstream in(m->getContent());
            std::string op; in >> op;
            if (op == "need") {
                long id; int k; std::string req; in >> id >> k >> req;
                r_->onNeed(id, req);
            } else if (op == "avis") {
                long id; int k; us ta, d; std::string deb; in >> id >> k >> ta >> d >> deb;
                r_->onAvis(id, k, deb);
            } else if (op == "ack") {
                long seq; in >> seq;
                r_->unacked.erase(seq);
            } else if (op == "interest") {
                long id; std::string req; in >> id >> req;
                r_->onNeed(id, req);
            }
        }
        block();
    }
    bool done() override { return false; }
private:
    Robot* r_;
};

/** Réémission des mises à jour du registre non acquittées. */
class Retx : public Behaviour {
public:
    explicit Retx(Robot* r) : Behaviour(r), r_(r) {}
    void action() override {
        const us t = nowUs();
        us next = INT64_MAX;
        for (auto& [seq, p] : r_->unacked) {
            if (p.second <= t) {
                sendXp(r_, r_->name_, "registre", "rel " + std::to_string(seq) + " " + p.first);
                p.second = t + us(G.P.retx_ms * MS);
            }
            next = std::min(next, p.second);
        }
        if (next == INT64_MAX) block(); else blockUntil(at(next));
    }
    bool done() override { return false; }
private:
    Robot* r_;
};

void Robot::sendReg(const std::string& content) {
    if (!G.P.reliable) { sendXp(this, name_, "registre", content); return; }
    const long seq = ++reg_seq;
    sendXp(this, name_, "registre", "rel " + std::to_string(seq) + " " + content);
    unacked[seq] = {content, nowUs() + us(G.P.retx_ms * MS)};
    retx->restart();
}

/** Mode réel : à l'horizon, écrit les compteurs du processus et termine. */
class Horizon : public Behaviour {
public:
    Horizon(Agent* a, std::function<void()> fin) : Behaviour(a), fin_(std::move(fin)) {}
    void action() override {
        const us h = us((G.P.arrivals_s + 10 * G.P.delta_s) * SEC);
        if (nowUs() < h) { blockUntil(at(h)); return; }
        fin_();
        G.log->flush();
        std::_Exit(0);
    }
    bool done() override { return false; }   // Behaviour::done() vaut vrai par défaut
private:
    std::function<void()> fin_;
};

static void openLog(const std::string& name) {
    static std::ofstream f;
    f.open(G.logdir + "/" + name + ".log");
    G.log = &f;
}

void Robot::setup() {
    if (G.real) {
        openLog(name_);
        addBehaviour(new Horizon(this, [this] {
            logEv("stats", G.opens, G.closes, G.tasks_done, G.truncations, G.a1_fail, G.defector_skips,
                  G.wait_s, long(tasks.size()) + (waiting ? 1 : 0), long(defector));
        }));
    }
    retx = new Retx(this);
    addBehaviour(retx);
    offers = new Offers(this, this, name_);
    addBehaviour(offers);
    addBehaviour(new XpInbox(this));
    task_bhv = new TaskBhv(this);
    addBehaviour(task_bhv);
}

static void addHorizon(Agent* a) { a->addBehaviour(new Horizon(a, [] {})); }

// ── Domaine PDDL ────────────────────────────────────────────────────────────

static std::string domainPddl() {
    return R"((define (domain casier)
  (:requirements :strips :typing)
  (:types tiroir)
  (:predicates (ferme ?t - tiroir) (ouvert ?t - tiroir) (accede ?t - tiroir)
               (voisins ?g ?t ?d - tiroir))
  (:action ouvrir
    :parameters (?t ?g ?d - tiroir)
    :precondition (and (ferme ?t) (voisins ?g ?t ?d) (ferme ?g) (ferme ?d))
    :effect (and (ouvert ?t) (not (ferme ?t))))
  (:action acceder
    :parameters (?t - tiroir)
    :precondition (ouvert ?t)
    :effect (accede ?t))
  (:action fermer
    :parameters (?t - tiroir)
    :precondition (ouvert ?t)
    :effect (and (ferme ?t) (not (ouvert ?t)))))
)";
}

static std::string problemPddl(int nT) {
    std::ostringstream p;
    p << "(define (problem casier-gen) (:domain casier)\n  (:objects bord";
    for (int j = 0; j < nT; ++j) p << " " << tname(j);
    p << " - tiroir)\n  (:init (ferme bord)";
    for (int j = 0; j < nT; ++j) {
        const std::string g = (j % G.P.tiroirs > 0) ? tname(j - 1) : "bord";
        const std::string d = (j % G.P.tiroirs + 1 < G.P.tiroirs) ? tname(j + 1) : "bord";
        p << " (ferme " << tname(j) << ") (voisins " << g << " " << tname(j) << " " << d << ")";
    }
    p << ")\n  (:goal (and (ferme t0))))\n";
    return p.str();
}

// ── Programme ───────────────────────────────────────────────────────────────

static void header() {
    std::cout << "seed,regime,guard,modules,tiroirs,robots,think_s,delta_s,loss,"
                 "tasks_arrived,tasks_done,opens,closes,obligations,transfers,truncations,"
                 "redundant,ruptures,imputed_ok,illegit,a1_fail,degraded_s,wait_s,"
                 "e_mean,margin_mean_s,msgs_sent,msgs_dropped,end_s,stuck,deadlock,defect,ruptures_defector,defector_skips,reliable,origin_ok,calib,fault_rate_h,fault_dur_s,faults,ruptures_faulty,intrus,intrusions,ruptures_intruded,ruptures_chain_faulty,dpan_s,life_max_s,lease_late,precond_viol,accept_void,resolve\n";
}

int main(int argc, char** argv) {
    Params& P = G.P;
    std::string trace;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--header") { header(); return 0; }
        if (i + 1 >= argc) { std::cerr << "valeur manquante pour " << a << "\n"; return 1; }
        const std::string v = argv[++i];
        if      (a == "--seed")     P.seed = std::stoull(v);
        else if (a == "--regime")   P.regime = v == "strict" ? Regime::Strict : v == "need" ? Regime::Need :
                                               v == "avis" ? Regime::Avis : v == "spec" ? Regime::Spec :
                                               v == "bail" ? Regime::Bail : v == "bail-fixe" ? Regime::BailFixe :
                                               v == "bail-ctrl" ? Regime::BailCtrl : Regime::Global;
        else if (a == "--guard")    P.guard = v == "full" ? Guard::Full : v == "optimistic" ? Guard::Optimistic : Guard::Lazy;
        else if (a == "--modules")  P.modules = std::stoi(v);
        else if (a == "--tiroirs")  P.tiroirs = std::stoi(v);
        else if (a == "--robots")   P.robots = std::stoi(v);
        else if (a == "--think")    P.think_s = std::stod(v);
        else if (a == "--arrivals") P.arrivals_s = std::stod(v);
        else if (a == "--delta")    P.delta_s = std::stod(v);
        else if (a == "--dpan")     P.dpan_s = std::stod(v);
        else if (a == "--loss")     P.loss = std::stod(v);
        else if (a == "--lambda")   P.lambda_ms = std::stod(v);
        else if (a == "--calib")    P.calib = v;
        else if (a == "--defect")   P.defect = std::stod(v);
        else if (a == "--fault-rate") P.fault_rate_h = std::stod(v);
        else if (a == "--fault-dur")  P.fault_dur_s = std::stod(v);
        else if (a == "--intrus")     P.intrus = std::stod(v);
        else if (a == "--intrus-dur") P.intrus_dur_s = std::stod(v);
        else if (a == "--reliable") P.reliable = std::stoi(v) != 0;
        else if (a == "--resolve")  P.resolve = std::stoi(v) != 0;
        else if (a == "--scale")    P.scale = std::stod(v);
        else if (a == "--real")     { G.real = true; G.logdir = v; }
        else if (a == "--trace")    trace = v;
        else { std::cerr << "option inconnue " << a << "\n"; return 1; }
    }
    Logger::getInstance().setLogLevel(LogLevel::WARNING);
    std::ofstream out;
    if (!trace.empty()) { out.open(trace); Logger::getInstance().setJsonSink(&out); }

    // Durées physiques mises à l'échelle (mode réel : le temps passe vraiment).
    for (double* x : {&P.think_s, &P.arrivals_s, &P.w_lo, &P.w_hi, &P.c_open, &P.c_close, &P.delta_s,
                      &P.dpan_s, &P.fault_dur_s, &P.intrus_dur_s}) *x *= P.scale;
    if (P.scale != 1) P.fault_rate_h /= P.scale;
    const int nT = P.modules * P.tiroirs;
    if (nT > MAX_T || P.robots > MAX_R) { std::cerr << "trop de tiroirs ou de robots\n"; return 1; }
    if (G.real && isBail(P.regime)) { std::cerr << "bail : simulation seulement\n"; return 1; }
    if (G.real && P.intrus > 0) { std::cerr << "intrusions : simulation seulement\n"; return 1; }
    void* mem = mmap(nullptr, sizeof(Shared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (mem == MAP_FAILED) { std::perror("mmap"); return 1; }
    G.shm = new (mem) Shared();
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setpshared(&ma, PTHREAD_PROCESS_SHARED);
    pthread_mutex_init(&G.shm->mtx, &ma);
    G.env = G.shm->drawers; G.nT = nT;
    G.planner = PddlPlanner::fromStrings(domainPddl(), problemPddl(P.tiroirs));
    Monitor mon; G.mon = &mon;

    SimExecutor::Options o;
    o.seed = P.seed;
    // Lois empiriques mesurées en mode réel (calibrage), sinon lois nominales.
    auto samples = [&](const std::string& kind) {
        std::vector<std::chrono::microseconds> v;
        for (const char* suf : {".recepteur", ".emetteur"}) {
            std::ifstream in(P.calib + suf);
            std::string k; long x;
            while (in >> k >> x) if (k == kind) v.emplace_back(x);
        }
        if (v.empty()) { std::cerr << "calibrage : aucune mesure " << kind << " dans " << P.calib << "\n"; std::exit(1); }
        return v;
    };
    if (!P.calib.empty()) G.plan_law = laws::empirical(samples("plan"));
    o.default_link.delay = !P.calib.empty() ? laws::empirical(samples("com")) : laws::uniform(std::chrono::microseconds(us(P.delay_lo_ms * MS)),
                                         std::chrono::microseconds(us(P.delay_hi_ms * MS)));
    o.default_link.loss = P.loss;
    o.horizon = time::fromMicros(us((P.arrivals_s + 10 * P.delta_s) * SEC));
    // En mode réel, aucun exécuteur simulé ne doit exister avant le fork : il
    // installerait une horloge virtuelle dont les processus fils hériteraient.
    std::unique_ptr<SimExecutor> simp;
    if (!G.real) { simp = std::make_unique<SimExecutor>(o); G.sim = simp.get(); }

    Registre reg; G.reg = &reg;
    std::vector<std::unique_ptr<Robot>> robots;
    for (int i = 0; i < P.robots; ++i) robots.push_back(std::make_unique<Robot>("r" + std::to_string(i), i));
    if (G.real) {
        const int nd = int(std::lround(P.defect * P.robots));
        for (int i = 0; i < nd && i < P.robots; ++i) robots[i]->defector = true;
        for (auto& r : robots) G.robots[r->name_] = r.get();
        std::ofstream(G.logdir + "/params.txt") << "seed " << P.seed << "\nregime " << name(P.regime)
            << "\nguard " << name(P.guard) << "\nmodules " << P.modules << "\ntiroirs " << P.tiroirs
            << "\nrobots " << P.robots << "\ndelta_us " << us(P.delta_s * SEC) << "\nscale " << P.scale
            << "\ndefect " << P.defect << "\nreliable " << P.reliable << "\n";
        // L'expérience commence dans 3 s : le temps que tous les processus démarrent.
        G.shm->t0 = time::toMicros(time::RealClock::instance().now()) + 3 * SEC;
        AgentCore::initAgentSystem();
        reg.init();
        for (auto& r : robots) r->init();
        AgentCore::syncAgentSystem();
        return 0;
    }
    SimExecutor& sim = *simp;
    sim.add(reg);
    // Les ⌊defect·N⌉ premiers robots sont non coopératifs.
    const int nd = int(std::lround(P.defect * P.robots));
    for (int i = 0; i < nd && i < P.robots; ++i) robots[i]->defector = true;
    G.intrus_rng.emplace(random::Rng::derive(P.seed, "intrus"));
    for (auto& r : robots) { G.robots[r->name_] = r.get(); G.robot_ptr[r->name_] = r.get(); }
    for (auto& r : robots) sim.add(*r);
    sim.run();
    if (std::getenv("XP_DEBUG")) {
        for (int k = 0; k < G.nT; ++k)
            if (!G.env[k].user.empty() || G.env[k].open)
                std::cerr << tname(k) << " open=" << G.env[k].open << " user=" << G.env[k].user << " oblig=" << G.env[k].oblig << "\n";
        for (auto& r : robots)
            std::cerr << r->name_ << " waiting=" << r->waiting << " k=" << r->cur_k << " deciding=" << r->deciding
                      << " held=" << r->held.size() << " tasks_left=" << r->tasks.size() << "\n";
    }
    if (sim.livelockDetected()) std::cerr << "LIVELOCK à " << nowUs() / 1e6 << " s\n";
    mon.eTick();
    Logger::getInstance().setJsonSink(nullptr);

    // Robots bloqués à la fin : tâches restantes ou attente sans issue.
    long stuck = 0;
    for (auto& r : robots) if (r->waiting || !r->tasks.empty()) ++stuck;
    // Interblocage : plus aucun événement avant l'horizon alors qu'il reste du travail.
    const bool deadlock = stuck > 0 && nowUs() < time::toMicros(o.horizon) - us(P.delta_s * SEC);
    const auto st = sim.simTransport().stats();
    const double end_s = double(nowUs()) / SEC;
    double life_end = mon.life_max_s;              // obligations encore pendantes à la fin
    for (auto& ob : mon.obs) if (ob.pending) life_end = std::max(life_end, double(nowUs() - ob.t) / SEC);
    std::cout << P.seed << ',' << name(P.regime) << ',' << name(P.guard) << ',' << P.modules << ','
              << P.tiroirs << ',' << P.robots << ',' << P.think_s << ',' << P.delta_s << ',' << P.loss << ','
              << G.tasks_arrived << ',' << G.tasks_done << ',' << G.opens << ',' << G.closes << ','
              << mon.obs.size() << ',' << mon.transfers << ',' << G.truncations << ','
              << mon.redundant << ',' << mon.ruptures << ',' << mon.imputed_ok << ',' << G.illegit << ','
              << G.a1_fail << ',' << G.degraded_s << ',' << G.wait_s << ','
              << (end_s > 0 ? mon.e_integral / end_s : 0) << ','
              << (mon.acquitted ? mon.margin_s / mon.acquitted : 0) << ','
              << st.sent << ',' << st.dropped << ',' << end_s << ',' << stuck << ',' << deadlock << ',' << P.defect << ',' << mon.ruptures_defector << ',' << G.defector_skips << ',' << P.reliable << ',' << mon.origin_ok << ',' << (P.calib.empty() ? 0 : 1) << ',' << P.fault_rate_h << ',' << P.fault_dur_s << ',' << G.faults
              << ',' << mon.ruptures_faulty << ',' << P.intrus << ',' << G.intrusions << ',' << mon.ruptures_intruded << ',' << mon.ruptures_chain_faulty << ',' << P.dpan_s << ',' << life_end << ',' << G.lease_late << ',' << mon.precond_viol << ',' << mon.accept_void << ',' << P.resolve << '\n';
    return 0;
}
