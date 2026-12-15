#!/usr/bin/python3
# -*- coding: utf-8 -*-
from amsagv.graph_gen import tag_map, tag_dets

class Planning(object):
    def __init__(self):
        pass

    def find_path(self, start_id, goal_id):
        '''Find the shortest path
    
        Inputs:
          start_id - Id of the start tag.
          goal_id  - Id of the goal tag.
            
        Outputs:
          path - A list of ordered tags that lead from the start tag to the goal tag
                 (including start and goal tag) or an empty list if path is not found.
        '''
        path = []

        # Tagi, ki še niso implementirani.
        unimplemented_tags = {137, 142, 132, 143}
    
        # Neznanega zacetka ali cilja ni mogoce povezati.
        if start_id not in tag_map or goal_id not in tag_map:
            return path

        # Ne uporabljamo se neimplementiranih tagov.
        if start_id in unimplemented_tags or goal_id in unimplemented_tags:
            return path

        def h(tag_id):
            # Hevristika h: zracna razdalja od vozlisca do cilja.
            x, y = tag_dets[tag_id]
            gx, gy = tag_dets[goal_id]
            # Majhen popravek zaradi zaokrozenih dolzin v tag_map.
            return 0.99 * ((x - gx)**2 + (y - gy)**2)**0.5

        # Q hrani vozlisca za pregled, Z pa ze obdelana vozlisca.
        # Vsak zapis je [ID, g, f, predhodnik].
        # g je prevozena razdalja, f = g + h pa ocena celotne poti.
        # Predhodnik je prejsnji zapis; zacetek ga nima (None).
        Q = []
        Q.append([start_id, 0, h(start_id), None])
        Z = []

        while Q:
            # Uredimo po f (element 2) in vzamemo najboljsi zapis.
            Q.sort(key=lambda x: x[2])
            a = Q.pop(0)
            current = a[0]

            # Od cilja sledimo predhodnikom nazaj do zacetka.
            if current == goal_id:
                Z.append(a)
                while a is not None:
                    path.append(a[0])
                    a = a[3]
                path.reverse()
                break

            # tag_map hrani pare: sosed, dolzina, sosed, dolzina ...
            links = tag_map[current]
            for i in range(0, len(links), 2):
                neighbor, distance = links[i:i + 2]
                # ID 0 pomeni, da povezave v tej smeri ni.
                if neighbor == 0:
                    continue

                # Preskocimo neimplementirane tage.
                if neighbor in unimplemented_tags:
                    continue
                
                # Ze obdelanega soseda preskocimo; primerjamo samo ID.
                if any(s[0] == neighbor for s in Z):
                    continue
                new_g = a[1] + distance
                new_f = new_g + h(neighbor)
                for s in Q:
                    if s[0] == neighbor:
                        # Sosed je ze v Q: posodobimo ga le za krajso pot.
                        if new_g < s[1]:
                            s[1] = new_g
                            s[2] = new_f
                            s[3] = a
                        break
                else:
                    # Soseda se ni v Q, zato dodamo nov zapis.
                    Q.append([neighbor, new_g, new_f, a])

            # Vse sosede smo pregledali, zato a dodamo med obdelane.
            Z.append(a)
    
        return path

    def generate_actions(self, path):
        '''Generate a list of actions for given path
    
        Inputs:
          path - A list of ordered tags that lead from the start tag to the goal tag
                 (including start and goal tag) or an empty list if path is not found.

        Outputs:
          actions - A list of actions the AGV need to execute in order to reach the goal tag
                    from the start tag or an empty list if no action is required/possible.
        '''
        actions = []

        # Tagi, ki se ne uporabljajo, ker se niso implementirani.
        unimplemented_tags = {137, 142, 132, 143}

        # Preverimo, ali pot vsebuje neimplementirane tage.
        if any(tag in unimplemented_tags for tag in path):
            return actions

        # Akcija: (smer, ID zacetnega vozlisca, dolzina odseka).
        # Pari v tag_map so po vrsti: levo, desno, naravnost.
        directions = ('left', 'right', 'straight')
        # Zaporedni pari poti, npr. [2, 3, 112] -> (2, 3), (3, 112).
        for start, goal in zip(path, path[1:]):
            if start not in tag_map or goal not in tag_map:
                return []
            links = tag_map[start]
            for i in range(0, len(links), 2):
                if links[i] == goal:
                    # i = 0, 2, 4; i // 2 izbere smer 0, 1, 2.
                    actions.append((directions[i // 2], start, links[i + 1]))
                    break
            else:
                # Ta else se izvede, ce zanka ni nasla povezave (ni break).
                return []

        return actions



if __name__ == '__main__':
    planning = Planning()
    path = planning.find_path(2, 12)
    print(path)
    actions = planning.generate_actions(path)
    print(actions)
