// smoke — vérifie la chaîne gAgent + S-Planner sur le casier.
//
// 1. Plan strict : but propre (accede t2) + obligation (libre).
// 2. Analyse causale du même plan relativement au seul but propre :
//    l'action (fermer t2) doit apparaître retirable (test (R1)–(R3)).
// 3. Validation du plan tronqué (condition (A1)).

#include <gagent/planning/PddlPlanner.hpp>

#include <iostream>
#include <string>
#include <vector>

using gagent::planning::PddlPlanner;

int main() {
    const std::string dir = XP_DOMAINS_DIR "/casier/";
    auto planner = PddlPlanner::fromFiles(dir + "domain.pddl", dir + "p01.pddl");

    auto strict = planner->solve();
    if (!strict.solved()) { std::cerr << "pas de plan strict\n"; return 1; }
    std::cout << "plan strict :";
    for (auto& s : strict.steps) std::cout << ' ' << s;
    std::cout << '\n';

    gagent::planning::Query propre;
    propre.goal = std::vector<std::string>{"(accede t2)"};
    auto an = planner->analyze(strict.steps, propre);
    std::vector<std::string> tronque;
    bool fermer_retirable = false;
    for (std::size_t k = 0; k < an.steps.size(); ++k) {
        std::cout << "  " << an.steps[k].action
                  << (an.steps[k].removable ? "  [retirable]" : "") << '\n';
        if (an.steps[k].removable) {
            if (an.steps[k].action == "(fermer t2)") fermer_retirable = true;
        } else {
            tronque.push_back(an.steps[k].action);
        }
    }

    auto check = planner->validate(tronque, propre);
    std::cout << "plan tronqué valide (A1) : " << (check.valid ? "oui" : "non") << '\n';
    return (fermer_retirable && check.valid) ? 0 : 1;
}
