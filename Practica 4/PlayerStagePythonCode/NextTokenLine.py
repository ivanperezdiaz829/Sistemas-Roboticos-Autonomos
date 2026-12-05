def next_token_line(f, token):
    """Busca la siguiente línea del fichero que contiene `token`.

    IN:
        f     - fichero abierto en modo texto
        token - cadena a buscar
    OUT:
        (next_line, pos)
        next_line - línea encontrada (sin salto de línea), o None si se llegó al final
        pos       - índice (base 0) de la primera aparición de `token`, o None
    """
    while True:
        line = f.readline()
        if line == "":  # fin de fichero
            return None, None
        line = line.rstrip("\r\n")
        pos = line.find(token)
        if pos != -1:
            return line, pos