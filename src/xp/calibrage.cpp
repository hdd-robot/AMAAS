// calibrage — mesure de Δ_com et Δ_plan en mode réel (section 8.5).
//
// Deux agents gAgent, chacun dans son processus (fork), communiquent par
// ZeroMQ :
//   « emetteur » envoie N messages horodatés (horloge monotone, commune aux
//     processus d'une même machine), puis N demandes d'acceptation ;
//   « recepteur » mesure le délai de bout en bout de chaque message, et,
//     pour chaque demande, planifie l'acquittement avec S-Planner (sans
//     cache) sur un état de module tiré au hasard, puis répond.
// Le récepteur écrit une ligne par mesure dans <sortie> :
//   com <délai_us>          délai d'un message
//   plan <décision_us>      réception de la demande → envoi de la réponse
//   rtt <aller-retour_us>   (écrit par l'émetteur) demande → réponse
//
//   calibrage <sortie> [N] [intervalle_us]

#include <gagent/core/Agent.hpp>
#include <gagent/core/AgentCore.hpp>
#include <gagent/core/Behaviour.hpp>
#include <gagent/planning/PddlPlanner.hpp>
#include <gagent/random/Random.hpp>

#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace gagent;
using gagent::planning::PddlPlanner;
using gagent::planning::Query;

static std::int64_t monoUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

static std::string OUT;
static int N = 2000;
static int GAP_US = 2000;
static const int T = 3;

static std::string tn(int j) { return "t" + std::to_string(j); }

static const char* DOMAIN_PDDL = R"((define (domain casier)
  (:requirements :strips :typing)
  (:types tiroir)
  (:predicates (ferme ?t - tiroir) (ouvert ?t - tiroir) (accede ?t - tiroir)
               (voisins ?g ?t ?d - tiroir))
  (:action ouvrir :parameters (?t ?g ?d - tiroir)
    :precondition (and (ferme ?t) (voisins ?g ?t ?d) (ferme ?g) (ferme ?d))
    :effect (and (ouvert ?t) (not (ferme ?t))))
  (:action acceder :parameters (?t - tiroir) :precondition (ouvert ?t) :effect (accede ?t))
  (:action fermer :parameters (?t - tiroir) :precondition (ouvert ?t)
    :effect (and (ferme ?t) (not (ouvert ?t))))))";

static std::string problemPddl() {
    std::ostringstream p;
    p << "(define (problem casier-module) (:domain casier) (:objects bord";
    for (int j = 0; j < T; ++j) p << " " << tn(j);
    p << " - tiroir) (:init (ferme bord)";
    for (int j = 0; j < T; ++j)
        p << " (ferme " << tn(j) << ") (voisins " << (j > 0 ? tn(j - 1) : "bord") << " " << tn(j) << " "
          << (j + 1 < T ? tn(j + 1) : "bord") << ")";
    p << ") (:goal (and (ferme t0))))";
    return p.str();
}

static void sendTo(Agent* a, const std::string& from, const std::string& to, const std::string& c) {
    ACLMessage m(ACLMessage::Performative::INFORM);
    m.setSender(AgentIdentifier{from});
    m.addReceiver(AgentIdentifier{to});
    m.setProtocol("calib");
    m.setContent(c);
    a->transport().send(to, m);
}

// ── Récepteur ───────────────────────────────────────────────────────────────

class RecepteurBhv : public Behaviour {
public:
    explicit RecepteurBhv(Agent* a) : Behaviour(a) {
        listen("recepteur");
        claim(messaging::MessageTemplate::forProtocol("calib"));
    }
    void onStart() override {
        out_.open(OUT + ".recepteur");
        planner_ = PddlPlanner::fromStrings(DOMAIN_PDDL, problemPddl());
    }
    void action() override {
        while (auto m = receive()) {
            const std::int64_t t = monoUs();
            std::istringstream in(m->getContent());
            std::string op; long seq; std::int64_t ts; in >> op >> seq >> ts;
            if (op == "ping") { out_ << "com " << (t - ts) << "\n"; ++pings_; }
            else if (op == "plan") {
                out_ << "com " << (t - ts) << "\n";
                unsigned mask; int k; in >> mask >> k;
                // décision d'acceptation : état du module (k ouvert), but accéder + fermer
                std::vector<std::string> st{"(ferme bord)"};
                for (int j = 0; j < T; ++j) {
                    const bool open = (mask >> j) & 1u || j == k;
                    st.push_back(std::string(open ? "(ouvert " : "(ferme ") + tn(j) + ")");
                    st.push_back("(voisins " + (j > 0 ? tn(j - 1) : std::string("bord")) + " " + tn(j) + " " +
                                 (j + 1 < T ? tn(j + 1) : std::string("bord")) + ")");
                }
                Query q; q.state = st;
                q.goal = std::vector<std::string>{"(accede " + tn(k) + ")", "(ferme " + tn(k) + ")"};
                PddlPlanner::SolveOptions so; so.heuristic = "hff";
                auto plan = planner_->solve(q, so);
                sendTo(this_agent, "recepteur", "emetteur",
                       "reply " + std::to_string(seq) + " " + std::to_string(monoUs()) + " " +
                       (plan.solved() ? "1" : "0"));
                out_ << "plan " << (monoUs() - t) << "\n";
                if (++plans_ >= N) { out_.flush(); done_ = true; return; }
            }
        }
        block();
    }
    bool done() override { return done_; }
private:
    std::ofstream out_;
    std::shared_ptr<PddlPlanner> planner_;
    long pings_ = 0, plans_ = 0;
    bool done_ = false;
};

class Recepteur : public Agent {
public:
    Recepteur() { setAgentName("recepteur"); }
    void setup() override { addBehaviour(new RecepteurBhv(this)); }
};

// ── Émetteur ────────────────────────────────────────────────────────────────

class EmetteurBhv : public Behaviour {
public:
    explicit EmetteurBhv(Agent* a) : Behaviour(a), rng_(42) {
        listen("emetteur");
        claim(messaging::MessageTemplate::forProtocol("calib"));
    }
    void onStart() override { out_.open(OUT + ".emetteur"); start_ = monoUs() + 1'000'000; }
    void action() override {
        const std::int64_t t = monoUs();
        if (t < start_) { block(std::chrono::microseconds(start_ - t)); return; }   // laisser démarrer le récepteur
        if (sent_ < N) {                     // phase 1 : messages horodatés, espacés
            sendTo(this_agent, "emetteur", "recepteur", "ping " + std::to_string(sent_) + " " + std::to_string(t));
            ++sent_;
            block(std::chrono::microseconds(GAP_US));
            return;
        }
        while (auto m = receive()) {         // phase 2 : demandes, une à la fois
            std::istringstream in(m->getContent());
            std::string op; long seq; in >> op >> seq;
            if (op == "reply" && seq == asked_ - 1) { out_ << "rtt " << (t - asked_t_) << "\n"; waiting_ = false; }
        }
        if (waiting_) { block(std::chrono::milliseconds(500)); return; }
        if (asked_ >= N) { out_.flush(); done_ = true; return; }
        const unsigned mask = unsigned(rng_.below(1u << T));
        const int k = int(rng_.below(T));
        asked_t_ = monoUs();
        sendTo(this_agent, "emetteur", "recepteur",
               "plan " + std::to_string(asked_) + " " + std::to_string(asked_t_) + " " +
               std::to_string(mask) + " " + std::to_string(k));
        ++asked_; waiting_ = true;
        block(std::chrono::milliseconds(500));
    }
    bool done() override { return done_; }
private:
    random::Rng rng_;
    std::ofstream out_;
    std::int64_t start_ = 0, asked_t_ = 0;
    long sent_ = 0, asked_ = 0;
    bool waiting_ = false, done_ = false;
};

class Emetteur : public Agent {
public:
    Emetteur() { setAgentName("emetteur"); }
    void setup() override { addBehaviour(new EmetteurBhv(this)); }
};

int main(int argc, char** argv) {
    if (argc < 2) { std::cerr << "usage : calibrage <sortie> [N] [intervalle_us]\n"; return 1; }
    OUT = argv[1];
    if (argc > 2) N = std::stoi(argv[2]);
    if (argc > 3) GAP_US = std::stoi(argv[3]);
    AgentCore::initAgentSystem();
    Recepteur r; r.init();
    Emetteur e;  e.init();
    AgentCore::syncAgentSystem();
    return 0;
}
