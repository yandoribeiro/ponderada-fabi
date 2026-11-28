# Navegação autônoma com grafos — Culling Games

Solução das duas partes da atividade: encontrar uma rota mínima com o mapa
disponível e construir um mapa pelos sensores para reproduzir essa rota.
O simulador original usa ROS 2 e pygame. A solução está no pacote
[`cg_navigation`](src/cg_navigation).

## Executar a atividade

### Preparar o ambiente

É necessário ter ROS 2, colcon, rosdep e pygame. Para Ubuntu 24.04, a referência
de instalação é o [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
Depois de instalar e configurar o ROS e inicializar o rosdep, na raiz do projeto:

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
```

Recompile todos os pacotes: a solução adiciona a interface `Observe.srv`.
Em cada terminal novo, carregue o ROS e o workspace com os dois comandos `source`.

### Abrir o simulador — terminal 1

Abra um terminal e inicie o simulador com o mapa `1.csv`:

```bash
cd ~/ponderada-fabi/navegacao-autonoma
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run cg maze --map 1.csv
```

Mantenha esse terminal e a janela do simulador abertos durante as duas partes.
Deixe a movimentação a cargo do navegador.

### Executar somente a parte 1 — terminal 2

Em outro terminal, execute a navegação com o mapa completo:

```bash
cd ~/ponderada-fabi/navegacao-autonoma
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run cg_navigation navigate \
  --mode part1 \
  --map 1.csv \
  --move-delay 0.05 \
  --output results/ros/mapa1/parte1
```

A parte 1 calcula e percorre a rota mínima, salva o resultado em
`results/ros/mapa1/parte1/part1.json` e encerra. A parte 2 só começa quando seu
comando for executado. Não feche o simulador ao terminar a parte 1.

### Executar somente a parte 2 — terminal 2

Depois que a parte 1 terminar, execute este comando no mesmo terminal, quando
quiser iniciar a exploração. Os comandos `source` também permitem usar um novo
terminal:

```bash
cd ~/ponderada-fabi/navegacao-autonoma
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run cg_navigation navigate \
  --mode part2 \
  --map 1.csv \
  --reference results/ros/mapa1/parte1/part1.json \
  --move-delay 0.05 \
  --output results/ros/mapa1/parte2
```

O programa reinicia o mesmo labirinto, explora pelos sensores, compara a rota
descoberta com a parte 1 e reinicia novamente para percorrê-la. Os resultados
ficam em `results/ros/mapa1/parte2`.

Na parte 2, `--reference` fornece uma evidência para comparação **depois** da
exploração. O explorador não recebe o mapa de referência. Sem esse argumento,
a parte 2 explora e executa a rota descoberta, mas não comprova igualdade com
uma execução anterior.

Use o mesmo nome de mapa nos comandos do simulador e das duas partes. Para
experimentar outros labirintos originais, substitua `1.csv` por `2.csv` até
`10.csv` e escolha diretórios de saída e referência correspondentes.

### Opcional: executar as duas partes em sequência

Com o simulador aberto e o terminal 2 preparado, use `--mode demo` somente quando
quiser iniciar a parte 2 automaticamente após a parte 1:

```bash
ros2 run cg_navigation navigate \
  --mode demo \
  --map 1.csv \
  --move-delay 0.05 \
  --output results/ros/mapa1/demo
```

Opções adicionais:

| Opção | Padrão | Finalidade |
| --- | --- | --- |
| `--mode` | `demo` | `part1`, `part2` ou as duas partes |
| `--map` | mapa atual | Nome do CSV instalado no simulador |
| `--output` | `results/ros` | Diretório das evidências |
| `--reference` | ausente | Arquivo `part1.json` para comparação |
| `--move-delay` | `0.02` | Pausa em segundos após cada movimento |
| `--timeout` | `15` | Tempo de espera pelos serviços |
| `--max-moves` | `100000` | Limite de movimentos da exploração |

### Resultados e comprovação

Cada execução completa gera:

| Arquivo | Conteúdo |
| --- | --- |
| `part1.json` | Mapa inicial, início, alvo, rota mínima e distância |
| `discovered_map.json` | Mapa construído, células observadas e percurso da exploração |
| `part2.json` | Rota descoberta, distância, resultado da execução e comparação |

As coordenadas da parte 1 são `(linha, coluna)` no mapa original. Na parte 2,
o ponto inicial é `(0, 0)` e as coordenadas são relativas a ele. `grid_origin`
informa a coordenada relativa do canto superior esquerdo da matriz salva.
O símbolo `?` representa uma célula desconhecida e nunca é usado como passagem.

Uma comprovação bem-sucedida apresenta `comparison.passed: true`, com a mesma
sequência de posições e o mesmo número de movimentos nas duas partes. A comparação
também verifica o mapa observado, o alvo, a validade da rota e a consistência do
arquivo de referência. Uma comparação reprovada interrompe a execução antes do
percurso final e mantém o relatório para diagnóstico.

`status: reached` registra o término da execução da rota. `planned` indica que
a rota foi calculada, mas a execução final ainda não foi confirmada. Se não houver
caminho, o programa registra `unreachable`, com rota e distância nulas. Nesse caso,
uma comparação aprovada significa que as duas partes concordaram sobre a ausência
de caminho; não significa que o robô chegou ao alvo.

Os movimentos da exploração ficam separados da distância da rota final.
Explorar um labirinto envolve visitas e retornos; esse percurso não precisa ser
mínimo. A otimização exigida aqui é o menor número de movimentos até o alvo,
considerando custo 1 por movimento.

## Como a solução funciona

### Parte 1: BFS com mapa completo

O serviço `/get_map` fornece a matriz. Cada célula transitável é um vértice e cada
movimento cardinal permitido é uma aresta. A busca em largura (BFS) usa uma fila,
registra o predecessor de cada vértice e reconstrói o caminho até o alvo.
Como todas as arestas têm custo 1, a BFS encontra uma rota mínima.

As duas partes usam a mesma ordem de vizinhos: cima, baixo, esquerda e direita.
Isso resolve empates de forma determinística quando há várias rotas mínimas.

### Parte 2: DFS com retorno e percepção local

O explorador começa com uma única célula conhecida. A cada posição, incorpora os
oito sensores ao mapa, escolhe uma célula livre ainda não visitada e se movimenta
até ela. Uma pilha mantém o caminho de retorno. Ao esgotar uma ramificação, o robô
volta fisicamente à posição anterior. O algoritmo é iterativo e funciona também
em mapas com ciclos.

A exploração ignora as coordenadas globais do robô e do alvo presentes na resposta
de `/move_command`. Sua posição relativa muda somente após movimentos confirmados.
O serviço `/get_map` não é chamado durante a parte 2.

Chegar ao alvo encerra a movimentação no simulador. Por isso, a DFS identifica o
alvo pelos sensores e adia sua entrada: explora toda a componente alcançável sem
atravessá-lo e retorna ao início. Não é necessário descobrir regiões acessíveis
somente depois de passar pelo alvo, pois uma rota mínima até ele termina na
primeira chegada. Assim, todas as células de qualquer rota mínima até um alvo
alcançável estão disponíveis no mapa construído.

Depois, a BFS calcula a rota usando apenas as células descobertas. A referência
da parte 1 entra somente na validação. O robô é reiniciado e executa essa rota.

### Sensores sincronizados

O tópico original `/culling_games/robot_sensors` continua disponível. O novo serviço
`/observe` retorna os mesmos oito valores em uma leitura síncrona, protegida pelo
mesmo bloqueio usado nos movimentos e no reinício. Isso evita associar ao robô
uma mensagem antiga do tópico depois de um movimento.

A resposta inclui `ready`: durante um reinício pendente, o navegador espera até
o pygame aplicar o novo estado. O serviço não expõe o mapa nem as coordenadas do
alvo. Também foram adicionadas verificações de borda, rejeição de comandos de
movimento inválidos e cópia independente do mapa consultado.

### Complexidade e organização

BFS e DFS têm custo de tempo `O(V + E)` e memória `O(V + E)` neste grafo de grau
limitado. A DFS percorre cada aresta da árvore de exploração duas vezes, totalizando
`2 × (V_visitados - 1)` movimentos antes da rota final. A matriz exportada também
ocupa espaço proporcional à sua área.

| Arquivo em `src/cg_navigation/cg_navigation` | Responsabilidade |
| --- | --- |
| `core.py` | BFS, DFS, representação das células e execução das rotas |
| `workflow.py` | Partes 1 e 2, comparação e arquivos de evidência |
| `ros_node.py` | Comunicação com os serviços ROS 2 |
| `offline.py` | Adaptador sem ROS para validar os algoritmos |

## Testes e evidências

### Verificação sem instalar ROS

Os testes usam somente a biblioteca padrão do Python:

```bash
python3 -m unittest discover -s src/cg_navigation/test -v
python3 scripts/validate_offline.py
```

O segundo comando executa as duas partes em todos os CSVs de `src/cg/maps` e
gera os relatórios em `results/offline`, incluindo `summary.json`. Para um mapa:

```bash
PYTHONPATH=src/cg_navigation python3 -m cg_navigation.offline --map src/cg/maps/test.csv --output results/offline/test
```

Foram executados 13 testes, incluindo 80 mapas aleatórios com semente fixa,
ciclos, becos sem saída, alvo inacessível, alvo adjacente, bordas abertas,
falhas de movimento, limite de exploração e referências incompatíveis. Parte
dos testes usa os métodos reais de `Game`, `Robot` e `Maze`, substituindo apenas
as dependências de ROS e de interface gráfica. Um teste adicional verifica a
compatibilidade do navegador com a propriedade `clients` somente de leitura do
`Node` do ROS.

A validação sem ROS passou nos 14 mapas do repositório. Exemplos reproduzíveis
estão versionados em [`examples/validation`](examples/validation/summary.json):

| Mapa | Distância nas duas partes | Movimentos de exploração | Comparação |
| --- | --- | --- | --- |
| `navigation_cycles.csv` | 8 | 38 | Aprovada |
| `navigation_dead_ends.csv` | 8 | 60 | Aprovada |
| `navigation_unreachable.csv` | Sem caminho | 18 | Aprovada |
| `test.csv` | 25 | 1454 | Aprovada |

Os três primeiros têm evidências versionadas. Para regenerá-las:

```bash
python3 scripts/validate_offline.py --maps src/cg/maps/navigation_cycles.csv src/cg/maps/navigation_dead_ends.csv src/cg/maps/navigation_unreachable.csv --output examples/validation
```

Os exemplos offline têm `execution_backend: headless`. A integração real com
ROS 2 Jazzy e pygame também foi executada no mapa com ciclos, usando o driver
de vídeo `dummy`: as duas partes chegaram ao alvo com a mesma rota de 8 movimentos,
com comparação aprovada e nenhuma consulta ao mapa completo durante a parte 2.
As [evidências ROS](examples/validation/ros_cycles/part2.json) estão versionadas
separadamente. Essa execução valida os serviços e a lógica do simulador sem abrir
uma janela visível.

### Verificação ao vivo com ROS

Após compilar e carregar o workspace, feche outros simuladores e execute:

```bash
bash scripts/validate_ros.sh
```

Esse script inicia o simulador real com o driver de vídeo `dummy` do pygame,
executa as duas partes via serviços ROS e verifica as rotas de 8 movimentos
no mapa com ciclos. Salva as evidências em `results/ros-smoke` e encerra o
simulador ao terminar. Para uma demonstração visual, use os dois terminais
descritos no início do README.

## Entrega e revisão para a prova

A entrega consiste no link deste repositório acessível ao professor, com as duas
partes e as instruções de execução. Antes de enviar, execute a demonstração com
ROS e confira os relatórios. O prazo indicado na atividade é 27/11. A entrega
vale 50% da nota e a prova escrita vale os outros 50%.

Para a prova, revise vértices e arestas no grid, fila da BFS, pilha da DFS,
controle de visitados, predecessores, caminhos mínimos e a diferença entre
explorar o ambiente e percorrer a rota final. A BFS garante o caminho mínimo
porque processa os vértices por distância crescente; a DFS foi escolhida para
explorar e retornar pelas ramificações.

## Uso manual do simulador original

Este documento fornece um tutorial sobre como construir, executar e interagir
com o projeto Culling Games ROS 2.

## 1. Construindo o Workspace

Antes de executar qualquer parte do projeto, você precisa construir os pacotes.
Navegue até a raiz do workspace e execute:

```bash
colcon build
```

Este comando irá compilar todos os pacotes (`cg`, `cg_interfaces`, `cg_teleop`).
Lembre-se de "source" o workspace em qualquer novo terminal que você abrir:

```bash
source install/setup.bash
```

## 2. Executando o Jogo

O jogo principal é uma janela Pygame que exibe o labirinto e o movimento do
robô.

Para iniciar o jogo, execute o seguinte comando em um terminal:

```bash
ros2 run cg maze
```

### Opções de Carregamento do Labirinto

Você pode especificar como o labirinto é carregado usando argumentos adicionais:

*   **Carregar um Labirinto Aleatório (Padrão):** Se nenhum argumento for fornecido, o jogo selecionará um labirinto aleatório do diretório `src/cg/maps`.
    ```bash
    ros2 run cg maze
    ```
*   **Carregar um Labirinto Específico:** Para carregar um labirinto pelo nome do arquivo (por exemplo, `test.csv`):
    ```bash
    ros2 run cg maze -- --map test.csv
    ```
*   **Gerar um Novo Labirinto:** Para gerar um novo labirinto aleatório e usá-lo imediatamente (esta opção tem precedência sobre `--map`):
    ```bash
    ros2 run cg maze -- --generate
    ```

## 3. Controlando o Robô

Existem duas maneiras de controlar o robô: usando o nó de teleoperação fornecido
ou enviando chamadas de serviço.

### Método A: Usando o Nó de Teleoperação por Teclado

Esta é a maneira mais fácil de jogar.

1.  Em um **terminal separado** (enquanto o comando `ros2 run cg maze` ainda
    estiver em execução), inicie o nó de teleoperação:
    ```bash
    ros2 run cg_teleop teleop_keyboard
    ```
2.  O terminal exibirá as teclas de atalho. Use as seguintes teclas neste
    terminal para mover o robô na janela do jogo:
    *   **Cima:** `w`, `k`, ou a tecla Seta para Cima
    *   **Baixo:** `s`, `j`, ou a tecla Seta para Baixo
    *   **Esquerda:** `a`, `h`, ou a tecla Seta para Esquerda
    *   **Direita:** `d`, `l`, ou a tecla Seta para Direita

### Método B: Enviando Chamadas de Serviço Manuais

Você também pode enviar comandos de movimento individuais usando o serviço
`/move_command`. Isso é útil para scripts ou depuração.

Para mover o robô um passo, use o comando `ros2 service call`. Por exemplo, para
mover para cima:

```bash
ros2 service call /move_command cg_interfaces/srv/MoveCmd "{direction: 'up'}"
```

Substitua `'up'` por `'down'`, `'left'` ou `'right'` para outras direções.

## 4. Sensoriamento do Ambiente

O robô publica continuamente seus arredores imediatos em um tópico. Isso simula
dados de sensores, mostrando o que está nas 8 células adjacentes (incluindo
diagonais).

*   **Tópico:** `/culling_games/robot_sensors`
*   **Tipo de Mensagem:** `cg_interfaces/msg/RobotSensors`

Para ver esses dados em tempo real, abra um novo terminal e execute:

```bash
ros2 topic echo /culling_games/robot_sensors
```

Você verá um fluxo de mensagens mostrando o que está nas células `up`, `down`,
`left`, `right`, `up_left`, etc., em relação ao robô.

## 5. Reiniciando o Jogo

O serviço `/reset` permite reiniciar o tabuleiro do jogo. Ele suporta dois
modos.

### Reiniciando o Labirinto Atual

Se você quiser tentar o *mesmo* labirinto novamente desde o início.

*   **Com Teleoperação:** Pressione a tecla `r` no terminal `cg_teleop`.
*   **Comando Manual:**
    ```bash
    ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"
    ```

### Carregando um Novo Labirinto Aleatório

Se você quiser um novo desafio com um labirinto novo e selecionado
aleatoriamente.

*   **Com Teleoperação:** Pressione a tecla `n` no terminal `cg_teleop`.
*   **Comando Manual:**
    ```bash
    ros2 service call /reset cg_interfaces/srv/Reset "{is_random: true}"
    ```
A resposta do serviço informará o nome do arquivo do novo labirinto que foi
carregado.

## 6. Obtendo os Dados Completos do Labirinto

Se você quiser obter o layout de todo o labirinto atual (por exemplo, para
construir um mapa externo), você pode usar o serviço `/get_map`.

```bash
ros2 service call /get_map cg_interfaces/srv/GetMap
```

Isso retornará uma representação "achatada" da grade do labirinto e suas
dimensões.
