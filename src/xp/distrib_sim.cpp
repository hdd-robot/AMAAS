// distrib_sim — simulation du domaine du distributeur (expérience X5).
//
// S stations de C emplacements, pleines au départ ; la condition protégée
// d'une station est « elle est pleine ». Deux classes d'agents :
//   magasinier : sort b boîtes d'une station pour une livraison (chaque boîte
//                retirée crée une obligation : obligations divisibles), puis
//                restaure chaque emplacement en allant chercher une boîte en
//                réserve — capacité propre au magasinier ;
//   ouvrier    : doit déposer q boîtes dans une station. Un emplacement libéré
//                est réservé à l'acquittement de son obligation (dépôt contre
//                ticket) : seul son débiteur peut y déposer. Un ouvrier ne
//                peut donc déposer qu'en reprenant une obligation, dont
//                l'acquittement — déposer sa boîte — lui est accessible.
// En régime strict, aucun ouvrier n'atteint son but ; le transfert rend ces
// buts atteignables et épargne au magasinier ses restaurations. Un ouvrier
// qui a q < b boîtes ne reprend qu'une partie des obligations d'une
// livraison (transfert partiel).
//
// Régimes : strict | need | avis. Une ligne CSV par exécution.

#include <gagent/core/Agent.hpp>
#include <gagent/core/Behaviour.hpp>
#include <gagent/core/Executor.hpp>
#include <gagent/planning/PddlPlanner.hpp>
#include <gagent/protocols/Propose.hpp>
#include <gagent/random/Random.hpp>
#include <gagent/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace gagent;
using namespace gagent::protocols;
using gagent::planning::PddlPlanner;
using gagent::planning::Query;
using us = std::int64_t;
static constexpr us SEC = 1'000'000, MS = 1'000;

enum class Regime { Strict, Need, Avis };
static const char* name(Regime r) { return r == Regime::Strict ? "strict" : r == Regime::Need ? "need" : "avis"; }

struct Params {
    std::uint64_t seed = 1;
    Regime regime = Regime::Need;
    int stations = 5, capacity = 6, magasiniers = 4, ouvriers = 6;
    double think_m = 60, think_o = 60;       // intervalle moyen entre tâches
    double arrivals_s = 3600;
    double c_take = 2, c_put = 2, c_restore = 8;   // prendre, déposer, restaurer (réserve + dépôt)
    double w_lo = 10, w_hi = 30;             // livraison
    double patience_s = 60;                  // un ouvrier abandonne au-delà
    double delta_s = 90, dpan_s = 5;
    double loss = 0, lambda_ms = 500;
    bool resolve = true;               // règle de résolution des offres (proposition du jeton)
    double delay_lo_ms = 5, delay_hi_ms = 50, plan_lo_ms = 10, plan_hi_ms = 100;
};

// ── État physique et normatif ───────────────────────────────────────────────

struct Slot { bool full = true; long oblig = -1; };     // un emplacement vide porte son obligation
struct Station { std::vector<Slot> slots; std::string user; };

struct Monitor;
class Registre;
struct Ctx {
    Params P;
    SimExecutor* sim = nullptr;
    std::vector<Station> st;
    std::vector<Behaviour*> waiters;
    Monitor* mon = nullptr;
    std::shared_ptr<PddlPlanner> planner;
    long takes = 0, restores = 0, puts = 0, deliveries = 0;
    long tasks_m = 0, tasks_m_done = 0, tasks_o = 0, tasks_o_done = 0, tasks_o_gaveup = 0;
    long boxes_o = 0, boxes_o_done = 0, partial = 0, truncations = 0, illegit = 0, a1_fail = 0;
    void notify() { for (auto* b : waiters) b->restart(); }
} G;
static us nowUs() { return time::toMicros(G.sim->now()); }

struct Monitor {
    struct Ob { int k; std::string origin, deb; us t, d; bool pending = true; us t_acq = -1; };
    std::vector<Ob> obs;
    long transfers = 0, ruptures = 0, redundant = 0;
    long create(const std::string& who, int k) {
        const us t = nowUs();
        obs.push_back({k, who, who, t, t + us(G.P.delta_s * SEC)});
        const long id = long(obs.size()) - 1;
        G.sim->schedule(time::fromMicros(obs[id].d), [this, id] {
            if (!obs[id].pending) return;
            ++ruptures;
            if (std::getenv("XP_DEBUG"))
                std::cerr << "rupture o" << id << " station " << obs[id].k << " née " << obs[id].t / 1e6
                          << " s, débiteur " << obs[id].deb << ", origine " << obs[id].origin << "\n";
        });
        return id;
    }
    void transfer(long id, const std::string& to) { if (obs[id].pending) { obs[id].deb = to; ++transfers; } }
    void undo(long id, const std::string& by) {
        if (!obs[id].pending) return;
        if (by != obs[id].deb) ++redundant;
        obs[id].pending = false; obs[id].t_acq = nowUs();
    }
    bool isDebtor(long id, const std::string& who) const { return obs[id].pending && obs[id].deb == who; }
    long precond_viol = 0, accept_void = 0;
    void checkAccept(long id, const std::string& from) {
        if (!obs[id].pending) ++accept_void; else if (obs[id].deb != from) ++precond_viol;
    }
};

// ── Planification (S-Planner, avec cache) ──────────────────────────────────

static const char* DOMAIN_PDDL = R"((define (domain distributeur)
  (:requirements :strips :typing)
  (:types emplacement)
  (:predicates (occupe ?s - emplacement) (vide ?s - emplacement) (pris ?s - emplacement)
               (livre ?s - emplacement) (depose ?s - emplacement) (en-main) (magasinier))
  (:action prendre :parameters (?s - emplacement)
    :precondition (occupe ?s)
    :effect (and (pris ?s) (vide ?s) (not (occupe ?s))))
  (:action livrer :parameters (?s - emplacement)
    :precondition (pris ?s)
    :effect (and (livre ?s) (not (pris ?s))))
  (:action restaurer :parameters (?s - emplacement)
    :precondition (and (magasinier) (vide ?s))
    :effect (and (occupe ?s) (not (vide ?s))))
  (:action deposer :parameters (?s - emplacement)
    :precondition (and (en-main) (vide ?s))
    :effect (and (occupe ?s) (depose ?s) (not (vide ?s)) (not (en-main))))))";

static std::string sname(int j) { return "s" + std::to_string(j); }
static std::string problemPddl(int n) {
    std::ostringstream p;
    p << "(define (problem distrib) (:domain distributeur) (:objects";
    for (int j = 0; j < n; ++j) p << ' ' << sname(j);
    p << " - emplacement) (:init";
    for (int j = 0; j < n; ++j) p << " (occupe " << sname(j) << ")";
    p << ") (:goal (and (occupe s0))))";
    return p.str();
}
static std::map<std::string, std::optional<std::vector<std::string>>> CS;
static std::map<std::string, std::vector<std::size_t>> CR;
static std::map<std::string, bool> CV;
static std::string key(const std::vector<std::string>& a, const std::vector<std::string>& b,
                       const std::vector<std::string>& c = {}) {
    std::string k; for (auto* v : {&a, &b, &c}) { for (auto& x : *v) k += x + ' '; k += '|'; } return k;
}
static std::optional<std::vector<std::string>> solve(const std::vector<std::string>& st, const std::vector<std::string>& g) {
    auto k = key(st, g); auto it = CS.find(k); if (it != CS.end()) return it->second;
    Query q; q.state = st; q.goal = g; PddlPlanner::SolveOptions so; so.heuristic = "hff";
    auto p = G.planner->solve(q, so);
    std::optional<std::vector<std::string>> r; if (p.solved()) r = p.steps;
    return CS[k] = r;
}
static std::vector<std::size_t> removable(const std::vector<std::string>& pl, const std::vector<std::string>& st,
                                          const std::vector<std::string>& g) {
    auto k = key(pl, st, g); auto it = CR.find(k); if (it != CR.end()) return it->second;
    Query q; q.state = st; q.goal = g;
    return CR[k] = G.planner->analyze(pl, q).removableSteps();
}
static bool valid(const std::vector<std::string>& pl, const std::vector<std::string>& st, const std::vector<std::string>& g) {
    auto k = key(pl, st, g); auto it = CV.find(k); if (it != CV.end()) return it->second;
    Query q; q.state = st; q.goal = g;
    return CV[k] = G.planner->validate(pl, q).valid;
}

// ── Messages et registre ────────────────────────────────────────────────────

static void sendXp(Agent* a, const std::string& from, const std::string& to, const std::string& c) {
    ACLMessage m(ACLMessage::Performative::INFORM);
    m.setSender(AgentIdentifier{from}); m.addReceiver(AgentIdentifier{to});
    m.setProtocol("xp"); m.setContent(c);
    a->transport().send(to, m);
}

class Registre : public Agent {
public:
    std::map<long, std::pair<int, std::string>> entries;   // id → (station, débiteur)
    std::map<int, std::vector<std::pair<std::string, int>>> needs;   // station → (ouvrier, boîtes)
    std::map<int, std::set<std::string>> subs;
    Registre() { setAgentName("registre"); }
    void setup() override;
    void fwd(long id, int k, const std::string& deb) {
        for (auto& [w, q] : needs[k])
            if (w != deb) sendXp(this, "registre", deb, "need " + std::to_string(id) + " " + w);
    }
    void handle(const std::string& c) {
        std::istringstream in(c); std::string op; in >> op;
        if (op == "create") { long id; int k; std::string d; in >> id >> k >> d; entries[id] = {k, d}; fwd(id, k, d); }
        else if (op == "accept") { long id; std::string d; in >> id >> d;
            auto it = entries.find(id); if (it != entries.end()) { it->second.second = d; fwd(id, it->second.first, d); } }
        else if (op == "done") { long id; in >> id; entries.erase(id); }
        else if (op == "need") { int k, q; std::string w; in >> k >> w >> q;
            needs[k].push_back({w, q});
            for (auto& [id, e] : entries) if (e.first == k && e.second != w)
                sendXp(this, "registre", e.second, "need " + std::to_string(id) + " " + w); }
        else if (op == "unneed") { int k; std::string w; in >> k >> w;
            auto& v = needs[k]; v.erase(std::remove_if(v.begin(), v.end(), [&](auto& p) { return p.first == w; }), v.end()); }
        else if (op == "sub") { int k; std::string a; in >> k >> a; subs[k].insert(a); }
        else if (op == "unsub") { int k; std::string a; in >> k >> a; subs[k].erase(a); }
        else if (op == "avis") { long id; int k; std::string d; in >> id >> k >> d;
            for (auto& a : subs[k]) if (a != d) sendXp(this, "registre", a, "avis " + std::to_string(id) + " " + d); }
    }
};
struct RegBhv : Behaviour {
    Registre* r;
    explicit RegBhv(Registre* x) : Behaviour(x), r(x) { listen("registre"); claim(messaging::MessageTemplate::forProtocol("xp")); }
    void action() override { while (auto m = receive()) r->handle(m->getContent()); block(); }
    bool done() override { return false; }
};
void Registre::setup() { addBehaviour(new RegBhv(this)); }

// ── Agents ──────────────────────────────────────────────────────────────────

class Robot;
struct Held { int k; int slot; us d; us ta = 0; bool discharged = false; bool offered = false;
              class Offer* offer = nullptr; std::deque<std::string> req; bool avis_sent = false;
              bool no_more_offers = false; };

class Offer : public ProposeInitiator {
public:
    Offer(Robot* r, long id, const std::string& to, const std::string& c, int tmo);
    void handleAccept(const ACLMessage&) override;
    void handleReject(const ACLMessage&) override { refused_ = true; }
    void onEnd() override;
    long id;
private:
    Robot* r_;
    bool refused_ = false;
};

class Offers : public ProposeResponder {
public:
    Offers(Robot* r, const std::string& n);
    Decision evaluateProposal(const ACLMessage& p) override;
    Robot* r_;
};

struct Task { us arrival; int k; int n; us w; };   // n : boîtes (b ou q)

class Robot : public Agent {
public:
    Robot(const std::string& n, bool mag) : mag_(mag), rng_(random::Rng::derive(G.P.seed, "agent-" + n)) {
        setAgentName(n); name_ = n;
        const double think = mag ? G.P.think_m : G.P.think_o;
        double t = 0;
        for (;;) {
            t += -think * std::log(rng_.uniform01OpenLow());
            if (t >= G.P.arrivals_s) break;
            const int k = int(rng_.below(G.P.stations));
            const int n = mag ? 1 + int(rng_.below(3)) : 1 + int(rng_.below(2));
            const double w = G.P.w_lo + (G.P.w_hi - G.P.w_lo) * rng_.uniform01();
            tasks.push_back({us(t * SEC), k, n, us(w * SEC)});
        }
        (mag ? G.tasks_m : G.tasks_o) += long(tasks.size());
        if (!mag) for (auto& tk : tasks) G.boxes_o += tk.n;
    }
    void setup() override;
    bool mag_;
    std::string name_;
    std::deque<Task> tasks;
    std::map<long, Held> held;
    Offers* offers = nullptr;
    Behaviour* task_bhv = nullptr;
    // ouvrier : tâche en cours
    bool waiting = false; int cur_k = -1; int to_place = 0; int deciding = 0;
    std::deque<long> accepted;   // obligations reprises, à acquitter en déposant

    void tryPropose(long id) {
        auto it = held.find(id); if (it == held.end()) return;
        Held& h = it->second;
        if (h.discharged || h.offer || h.no_more_offers || h.req.empty()) return;
        const us t = nowUs();
        if (t >= h.ta || h.ta + us(G.P.c_restore * SEC) + us(G.P.dpan_s * SEC) >= h.d) return;
        const std::string w = h.req.front(); h.req.pop_front();
        h.offer = new Offer(this, id, w, std::to_string(id) + " " + std::to_string(h.k) + " " + std::to_string(h.d),
                            int(std::max<us>(1, (h.ta - t) / MS)));
        h.offered = true;
        addBehaviour(h.offer);
    }
    void onNeed(long id, const std::string& w) {
        auto it = held.find(id); if (it == held.end()) return;
        auto& rq = it->second.req;
        if (std::find(rq.begin(), rq.end(), w) == rq.end()) rq.push_back(w);
        tryPropose(id);
    }
private:
    random::Rng rng_;
};

Offer::Offer(Robot* r, long i, const std::string& to, const std::string& c, int tmo)
    : ProposeInitiator(r, r->name_, to, c, "obligation", tmo), id(i), r_(r) {}
void Offer::handleAccept(const ACLMessage&) {
    auto it = r_->held.find(id); if (it == r_->held.end()) return;
    it->second.discharged = true;
    r_->task_bhv->restart();
}
void Offer::onEnd() {
    auto it = r_->held.find(id); if (it == r_->held.end()) return;
    if (it->second.offer == this) it->second.offer = nullptr;
    // Règle de résolution : une offre close sans refus explicite a pu être acceptée.
    if (G.P.resolve && !it->second.discharged && !refused_) { it->second.no_more_offers = true; return; }
    if (!it->second.discharged) r_->tryPropose(id);
}

Offers::Offers(Robot* r, const std::string& n) : ProposeResponder(r, n), r_(r) {}
ProposeResponder::Decision Offers::evaluateProposal(const ACLMessage& p) {
    std::istringstream in(p.getContent()); long id; int k; us d; in >> id >> k >> d;
    Robot* r = r_;
    if (r->mag_ || !r->waiting || r->cur_k != k || r->to_place - r->deciding <= 0) return Decision::Reject;
    ++r->deciding;
    // Plan d'acquittement (H3) : déposer une boîte dans l'emplacement libéré.
    struct Decider : Behaviour {
        Decider(Robot* r, std::string c, long id, int k, us d, std::string from)
            : Behaviour(r), r_(r), conv(std::move(c)), id(id), k(k), d(d), from(std::move(from)) {}
        void action() override {
            if (!res) {
                AsyncOptions o;
                o.sim_duration = laws::uniform(std::chrono::microseconds(us(G.P.plan_lo_ms * MS)),
                                               std::chrono::microseconds(us(G.P.plan_hi_ms * MS)));
                res = runAsync([]() -> us {
                    auto pl = solve({"(vide s0)", "(en-main)"}, {"(depose s0)"});
                    return pl ? us(pl->size()) * us(G.P.c_put * SEC) : -1;
                }, o);
                block(); return;
            }
            if (!res->ready()) { block(); return; }
            fin = true;
            --r_->deciding;
            const us t = nowUs(), wcet = res->get();
            const bool ok = r_->waiting && r_->cur_k == k && r_->to_place > 0 && wcet >= 0 &&
                            t + us(G.P.dpan_s * SEC) + wcet <= d;
            if (!ok) { r_->offers->respond(conv, false); r_->task_bhv->restart(); return; }
            if (!r_->offers->respond(conv, true)) { r_->task_bhv->restart(); return; }
            G.mon->checkAccept(id, from);
            G.mon->transfer(id, r_->name_);
            --r_->to_place;
            r_->accepted.push_back(id);
            sendXp(r_, r_->name_, "registre", "accept " + std::to_string(id) + " " + r_->name_);
            r_->task_bhv->restart();
        }
        bool done() override { return fin; }
        Robot* r_; std::string conv; long id; int k; us d; std::string from;
        std::shared_ptr<AsyncResult<us>> res; bool fin = false;
    };
    r->addBehaviour(new Decider(r, p.getConversationId(), id, k, d, p.getSender().name));
    return Decision::Defer;
}

/** Magasinier : prendre b boîtes, livrer, restaurer chaque emplacement (ou le céder). */
class MagBhv : public Behaviour {
public:
    explicit MagBhv(Robot* r) : Behaviour(r), r_(r) {}
    void action() override {
        const us t = nowUs();
        if (phase_ == 0) {                                   // attente de la tâche
            if (r_->tasks.empty()) { fin_ = true; return; }
            if (t < r_->tasks.front().arrival) { blockUntil(time::fromMicros(r_->tasks.front().arrival)); return; }
            cur_ = r_->tasks.front(); r_->tasks.pop_front(); phase_ = 1;
            G.waiters.push_back(this);
        }
        if (phase_ == 1) {                                   // attendre assez de boîtes et la station libre
            Station& S = G.st[cur_.k];
            std::vector<int> fulls;
            for (int j = 0; j < int(S.slots.size()); ++j) if (S.slots[j].full) fulls.push_back(j);
            if (!S.user.empty() || int(fulls.size()) < cur_.n) { block(); return; }
            G.waiters.erase(std::remove(G.waiters.begin(), G.waiters.end(), this), G.waiters.end());
            S.user = r_->name_;
            slots_.assign(fulls.begin(), fulls.begin() + cur_.n);
            planTask();
            phase_ = 2; step_ = -1; step_end_ = t;
        }
        if (phase_ == 2) {
            sendAvisIfDue();
            if (t < step_end_) { blockUntil(time::fromMicros(std::min(step_end_, nextAvis()))); return; }
            if (step_ >= 0) effect(steps_[step_]);
            ++step_;
            while (step_ < int(steps_.size()) && isRestore(step_) && skipRestore(step_)) ++step_;
            if (step_ >= int(steps_.size())) { finish(); restart(); return; }
            step_end_ = t + dur(steps_[step_]);
            blockUntil(time::fromMicros(std::min(step_end_, nextAvis())));
        }
    }
    bool done() override { return fin_; }
private:
    us dur(const std::string& s) const {
        if (s.rfind("(prendre", 0) == 0) return us(G.P.c_take * SEC);
        if (s.rfind("(livrer", 0) == 0) return cur_.w / cur_.n;
        return us(G.P.c_restore * SEC);
    }
    static int arg(const std::string& s) { auto p = s.find(" s"); return std::stoi(s.substr(p + 2)); }
    bool isRestore(int i) const { return steps_[i].rfind("(restaurer", 0) == 0; }

    void planTask() {
        // problème local : les b emplacements pris, nommés s0..s{b-1}
        std::vector<std::string> st{"(magasinier)"}, own, goal;
        for (int j = 0; j < cur_.n; ++j) {
            st.push_back("(occupe " + sname(j) + ")");
            own.push_back("(livre " + sname(j) + ")");
            goal.push_back("(livre " + sname(j) + ")"); goal.push_back("(occupe " + sname(j) + ")");
        }
        auto pl = solve(st, goal);
        if (!pl) { std::cerr << "pas de plan\n"; std::exit(2); }
        // Ordre d'exécution : toutes les prises, puis les livraisons, puis les
        // restaurations ; l'ordre est validé avant exécution.
        auto rank = [](const std::string& s) { return s.rfind("(prendre", 0) == 0 ? 0 : s.rfind("(livrer", 0) == 0 ? 1 : 2; };
        steps_ = *pl;
        std::stable_sort(steps_.begin(), steps_.end(), [&](auto& a, auto& b) { return rank(a) < rank(b); });
        if (!valid(steps_, st, goal)) ++G.a1_fail;
        state0_ = st; own_ = own;
        auto rem = removable(steps_, st, own);                       // test (R1)–(R3)
        removable_.assign(steps_.size(), false);
        for (auto i : rem) if (isRestore(int(i))) removable_[i] = true;
        // t_α : début des restaurations
        us t = nowUs(); ta_ = t;
        for (auto& s : steps_) { if (s.rfind("(restaurer", 0) == 0) break; ta_ += dur(s); }
        obl_.assign(cur_.n, -1);
        transferred_ = 0; taken_ = 0; delivered_ = 0;
    }
    void effect(const std::string& s) {
        Station& S = G.st[cur_.k];
        const int j = arg(s);
        if (s.rfind("(prendre", 0) == 0) {
            Slot& sl = S.slots[slots_[j]];
            sl.full = false; ++G.takes;
            const long id = G.mon->create(r_->name_, cur_.k);
            sl.oblig = id; obl_[j] = id;
            Held h; h.k = cur_.k; h.slot = slots_[j]; h.d = nowUs() + us(G.P.delta_s * SEC); h.ta = ta_;
            r_->held[id] = h;
            sendXp(r_, r_->name_, "registre", "create " + std::to_string(id) + " " + std::to_string(cur_.k) + " " + r_->name_);
            if (++taken_ == cur_.n) { S.user.clear(); G.notify(); }   // toutes les prises faites : station libérée
        } else if (s.rfind("(livrer", 0) == 0) {
            if (++delivered_ == cur_.n) ++G.deliveries;
        } else {                                                    // restaurer
            Slot& sl = S.slots[slots_[j]];
            const long id = obl_[j];
            if (!sl.full && sl.oblig == id) {
                sl.full = true; sl.oblig = -1; ++G.restores;
                G.mon->undo(id, r_->name_);
                sendXp(r_, r_->name_, "registre", "done " + std::to_string(id));
                G.notify();
            }
            auto it = r_->held.find(id);
            if (it != r_->held.end()) { if (it->second.offer) it->second.offer->cancel(); r_->held.erase(it); }
        }
    }
    /** Retirer la restauration de l'obligation j si son débiteur est déchargé. */
    bool skipRestore(int i) {
        if (!removable_[i]) return false;
        const int j = arg(steps_[i]);
        const long id = obl_[j];
        auto it = r_->held.find(id);
        if (it == r_->held.end()) return true;                      // déjà acquittée (D1)
        Held& h = it->second;
        if (G.P.regime == Regime::Strict || !h.discharged) { if (h.offer) h.offer->cancel(); return false; }
        std::vector<std::string> tr;
        for (std::size_t x = 0; x < steps_.size(); ++x) if (int(x) != i) tr.push_back(steps_[x]);
        if (G.mon->isDebtor(id, r_->name_)) ++G.illegit;
        ++G.truncations; ++transferred_;
        r_->held.erase(it);
        return true;
    }
    void finish() {
        ++G.tasks_m_done;
        if (transferred_ > 0 && transferred_ < cur_.n) ++G.partial;
        phase_ = 0;
    }
    void sendAvisIfDue() {
        if (G.P.regime != Regime::Avis) return;
        const us t = nowUs(), lam = us(G.P.lambda_ms * MS);
        for (auto& [id, h] : r_->held)
            if (!h.avis_sent && !h.discharged && t >= h.ta - lam && t < h.ta) {
                h.avis_sent = true;
                sendXp(r_, r_->name_, "registre", "avis " + std::to_string(id) + " " + std::to_string(h.k) + " " + r_->name_);
            }
    }
    us nextAvis() const {
        if (G.P.regime != Regime::Avis) return INT64_MAX;
        const us t = nowUs(), lam = us(G.P.lambda_ms * MS);
        us b = INT64_MAX;
        for (auto& [id, h] : r_->held) if (!h.avis_sent && !h.discharged && h.ta - lam > t) b = std::min(b, h.ta - lam);
        return b;
    }
    Robot* r_;
    int phase_ = 0, step_ = -1, transferred_ = 0, taken_ = 0, delivered_ = 0;
    bool fin_ = false;
    Task cur_{};
    us step_end_ = 0, ta_ = 0;
    std::vector<int> slots_;
    std::vector<long> obl_;
    std::vector<std::string> steps_, state0_, own_;
    std::vector<bool> removable_;
};

/** Ouvrier : déposer q boîtes, en reprenant des obligations ; abandon après la patience. */
class OuvBhv : public Behaviour {
public:
    explicit OuvBhv(Robot* r) : Behaviour(r), r_(r) {}
    void action() override {
        const us t = nowUs();
        if (phase_ == 0) {
            if (r_->tasks.empty()) { fin_ = true; return; }
            if (t < r_->tasks.front().arrival) { blockUntil(time::fromMicros(r_->tasks.front().arrival)); return; }
            cur_ = r_->tasks.front(); r_->tasks.pop_front();
            r_->waiting = true; r_->cur_k = cur_.k; r_->to_place = cur_.n; placed_ = 0;
            give_up_ = t + us(G.P.patience_s * SEC);
            if (G.P.regime == Regime::Need)
                sendXp(r_, r_->name_, "registre", "need " + std::to_string(cur_.k) + " " + r_->name_ + " " + std::to_string(cur_.n));
            if (G.P.regime == Regime::Avis)
                sendXp(r_, r_->name_, "registre", "sub " + std::to_string(cur_.k) + " " + r_->name_);
            phase_ = 1;
        }
        if (phase_ == 1) {
            if (depositing_) {                                     // dépôt en cours
                if (t < dep_end_) { blockUntil(time::fromMicros(dep_end_)); return; }
                const long id = depositing_id_; depositing_ = false;
                Slot* sl = slotOf(id);
                if (sl && !sl->full) {
                    sl->full = true; sl->oblig = -1; ++G.puts; ++G.boxes_o_done; ++placed_;
                    G.mon->undo(id, r_->name_);
                    sendXp(r_, r_->name_, "registre", "done " + std::to_string(id));
                    G.notify();
                }
            }
            if (!r_->accepted.empty()) {                          // acquitter une obligation reprise
                depositing_id_ = r_->accepted.front(); r_->accepted.pop_front();
                depositing_ = true; dep_end_ = t + us(G.P.c_put * SEC);
                blockUntil(time::fromMicros(dep_end_)); return;
            }
            const bool all = placed_ + r_->to_place == cur_.n && r_->to_place == 0;
            if (all || (t >= give_up_ && r_->deciding == 0)) {
                if (all) ++G.tasks_o_done; else ++G.tasks_o_gaveup;
                r_->waiting = false;
                if (G.P.regime == Regime::Need) sendXp(r_, r_->name_, "registre", "unneed " + std::to_string(cur_.k) + " " + r_->name_);
                if (G.P.regime == Regime::Avis) sendXp(r_, r_->name_, "registre", "unsub " + std::to_string(cur_.k) + " " + r_->name_);
                phase_ = 0; restart(); return;
            }
            if (t >= give_up_) { block(); return; }    // une décision est en cours : elle me réveillera
            blockUntil(time::fromMicros(give_up_));
        }
    }
    bool done() override { return fin_; }
private:
    Slot* slotOf(long id) {
        for (auto& S : G.st) for (auto& s : S.slots) if (s.oblig == id) return &s;
        return nullptr;
    }
    Robot* r_;
    int phase_ = 0, placed_ = 0;
    bool fin_ = false, depositing_ = false;
    long depositing_id_ = -1;
    Task cur_{};
    us give_up_ = 0, dep_end_ = 0;
};

struct Inbox : Behaviour {
    Robot* r;
    explicit Inbox(Robot* x) : Behaviour(x), r(x) { listen(x->name_); claim(messaging::MessageTemplate::forProtocol("xp")); }
    void action() override {
        while (auto m = receive()) {
            std::istringstream in(m->getContent()); std::string op; in >> op;
            if (op == "need") { long id; std::string w; in >> id >> w; r->onNeed(id, w); }
            else if (op == "avis") { long id; std::string d; in >> id >> d;
                if (!r->mag_ && r->waiting && r->to_place - r->deciding > 0) sendXp(r, r->name_, d, "interest " + std::to_string(id) + " " + r->name_); }
            else if (op == "interest") { long id; std::string w; in >> id >> w; r->onNeed(id, w); }
        }
        block();
    }
    bool done() override { return false; }
};

void Robot::setup() {
    offers = new Offers(this, name_);
    addBehaviour(offers);
    addBehaviour(new Inbox(this));
    task_bhv = mag_ ? static_cast<Behaviour*>(new MagBhv(this)) : new OuvBhv(this);
    addBehaviour(task_bhv);
}

// ── Programme ───────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
    Params& P = G.P;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--header") {
            std::cout << "seed,regime,stations,capacity,magasiniers,ouvriers,loss,tasks_m,tasks_m_done,tasks_o,"
                         "tasks_o_done,tasks_o_gaveup,boxes_o,boxes_o_done,takes,restores,puts,obligations,"
                         "transfers,truncations,partial,ruptures,redundant,illegit,a1_fail,msgs_sent,"
                         "ob_life_max_s,phi_max_s,phi_mean_s,precond_viol,accept_void,resolve\n";
            return 0;
        }
        const std::string v = argv[++i];
        if (a == "--seed") P.seed = std::stoull(v);
        else if (a == "--regime") P.regime = v == "strict" ? Regime::Strict : v == "need" ? Regime::Need : Regime::Avis;
        else if (a == "--stations") P.stations = std::stoi(v);
        else if (a == "--capacity") P.capacity = std::stoi(v);
        else if (a == "--magasiniers") P.magasiniers = std::stoi(v);
        else if (a == "--ouvriers") P.ouvriers = std::stoi(v);
        else if (a == "--think-m") P.think_m = std::stod(v);
        else if (a == "--think-o") P.think_o = std::stod(v);
        else if (a == "--loss") P.loss = std::stod(v);
        else if (a == "--resolve") P.resolve = std::stoi(v) != 0;
        else { std::cerr << "option inconnue " << a << "\n"; return 1; }
    }
    Logger::getInstance().setLogLevel(LogLevel::WARNING);
    G.st.assign(P.stations, Station{});
    for (auto& S : G.st) S.slots.assign(P.capacity, Slot{});
    G.planner = PddlPlanner::fromStrings(DOMAIN_PDDL, problemPddl(3));
    Monitor mon; G.mon = &mon;
    SimExecutor::Options o;
    o.seed = P.seed;
    o.default_link.delay = laws::uniform(std::chrono::microseconds(us(P.delay_lo_ms * MS)),
                                         std::chrono::microseconds(us(P.delay_hi_ms * MS)));
    o.default_link.loss = P.loss;
    o.horizon = time::fromMicros(us((P.arrivals_s + 10 * P.delta_s) * SEC));
    SimExecutor sim(o); G.sim = &sim;
    Registre reg; sim.add(reg);
    std::vector<std::unique_ptr<Robot>> ag;
    for (int i = 0; i < P.magasiniers; ++i) ag.push_back(std::make_unique<Robot>("m" + std::to_string(i), true));
    for (int i = 0; i < P.ouvriers; ++i) ag.push_back(std::make_unique<Robot>("o" + std::to_string(i), false));
    for (auto& a : ag) sim.add(*a);
    sim.run();
    if (sim.livelockDetected()) std::cerr << "boucle à instant constant détectée\n";
    if (std::getenv("XP_DEBUG")) {
        std::cerr << "fin à " << nowUs() / 1e6 << " s\n";
        for (std::size_t i = 0; i < mon.obs.size(); ++i)
            if (mon.obs[i].pending) std::cerr << "pendante o" << i << " st " << mon.obs[i].k << " deb " << mon.obs[i].deb << " d " << mon.obs[i].d / 1e6 << "\n";
        for (auto& a : ag) std::cerr << a->name_ << " waiting " << a->waiting << " tâches restantes " << a->tasks.size()
                                     << " held " << a->held.size() << " acceptées " << a->accepted.size() << "\n";
    }
    const auto ts = sim.simTransport().stats();
    // Dégradation continue de φ_k (« la station k est pleine ») : une station est
    // dégradée tant qu'au moins une de ses obligations est pendante ; un épisode
    // est l'union des intervalles [création, acquittement] qui se chevauchent.
    const us t_end = nowUs();
    double ob_life_max = 0, phi_max = 0, phi_sum = 0; long phi_n = 0;
    {
        std::map<int, std::vector<std::pair<us, us>>> iv;
        for (auto& o : mon.obs) {
            const us e = o.pending ? t_end : o.t_acq;
            ob_life_max = std::max(ob_life_max, double(e - o.t) / SEC);
            iv[o.k].push_back({o.t, e});
        }
        for (auto& [k, v] : iv) {
            std::sort(v.begin(), v.end());
            us a = v[0].first, b = v[0].second;
            auto flush = [&] { const double l = double(b - a) / SEC; phi_max = std::max(phi_max, l); phi_sum += l; ++phi_n; };
            for (std::size_t i = 1; i < v.size(); ++i) {
                if (v[i].first <= b) b = std::max(b, v[i].second);
                else { flush(); a = v[i].first; b = v[i].second; }
            }
            flush();
        }
    }
    std::cout << P.seed << ',' << name(P.regime) << ',' << P.stations << ',' << P.capacity << ',' << P.magasiniers << ','
              << P.ouvriers << ',' << P.loss << ',' << G.tasks_m << ',' << G.tasks_m_done << ',' << G.tasks_o << ','
              << G.tasks_o_done << ',' << G.tasks_o_gaveup << ',' << G.boxes_o << ',' << G.boxes_o_done << ','
              << G.takes << ',' << G.restores << ',' << G.puts << ',' << mon.obs.size() << ',' << mon.transfers << ','
              << G.truncations << ',' << G.partial << ',' << mon.ruptures << ',' << mon.redundant << ','
              << G.illegit << ',' << G.a1_fail << ',' << ts.sent << ',' << ob_life_max << ',' << phi_max << ','
              << (phi_n ? phi_sum / phi_n : 0) << ',' << mon.precond_viol << ',' << mon.accept_void << ','
              << P.resolve << '\n';
    return 0;
}
